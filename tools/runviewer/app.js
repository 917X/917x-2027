'use strict';
// Run viewer page.  tools/runviewer.py serves it, plus /api/runs (the run list, with each part's alerts, steps and
// where it ended), /api/run?name= (one log) and /api/note (saves a run's notes).  Charts are in charts.js.
//
// A run's page starts with what to look at: the robot's alerts in plain words (what happened, why it matters, what
// to try), and anything an auton did differently from its other runs.  The charts stay folded away under "Look
// closer" until you open them, or until a finding or a step opens them at the right moment.

const NUMERIC = [
  't', 'x', 'y', 'theta', 'track', 'vl', 'vr', 'err1', 'err2', 'lift', 'lift_tgt', 'arm', 'arm_tgt', 'claw',
  'claw_mm', 'lift_ma', 'arm_ma', 'drive_ma_l', 'drive_ma_r', 'joy_ly', 'joy_rx', 'batt', 'batt_mv', 't_drive',
  't_lift', 't_arm', 'batt_ma', 'lift_rpm', 'arm_rpm', 'ctrl', 'jolt', 'pitch', 'roll',
  'drive_lim', 'lift_lim', 'arm_lim', 'temp_lim',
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
  jolt: { name: 'Jolt', unit: 'g', c: 1 },
  // How many motors were at their limit (the most in each row's 50 ms).  calm: a count, so never a spike
  drive_lim: { name: 'Drive motors at their current limit', unit: 'motors', c: 1, calm: true, limit: true },
  lift_lim: { name: 'Lift motors at their current limit', unit: 'motors', c: 3, calm: true, limit: true },
  arm_lim: { name: 'Arm motor at its current limit', unit: 'motors', c: 4, calm: true, limit: true },
  temp_lim: { name: 'Motors cutting power from heat', unit: 'motors', c: 5, calm: true, limit: true },
  // Worked out from the others when a log loads (deriveCols)
  speed: { name: 'Speed', unit: 'in/s', c: 1 },
  side_v: { name: 'Sideways speed', unit: 'in/s', c: 2 },
  turn: { name: 'Turn rate', unit: '°/s', c: 1 },
  tilt: { name: 'Tilt', unit: '°', c: 1 },
};

// The charts under "Look closer" - one measure each, so one unit and one y axis.  caption says what the chart
// shows and what to look for, under its title
const PRESETS = [
  { id: 'drive', title: 'Drive speed', unit: 'rpm', series: [['vl', 'left'], ['vr', 'right']],
    caption: 'How fast each side of the drive turned.  Driving straight, the two lines sit on top of each other - one side lower than the other means it drags or slips.' },
  { id: 'err', title: 'Move error', unit: 'in or deg', series: [['err1', 'error 1'], ['err2', 'error 2']],
    caption: 'How far the current move still had to go.  It should drop to about 0 at the end of every move - if it levels off above 0, that move stopped short.',
    hint: 'Drive: left / right side.  Point-to-point and pure pursuit: distance / angle.  Turns and swings: error 1 only' },
  { id: 'motion', title: 'Robot speed', unit: 'in/s', series: [['speed', 'forward / back'], ['side_v', 'sideways']],
    caption: "How fast the robot moved, from odometry.  A tank drive can't drive sideways, so the sideways line should stay near 0 - a bump in it means the robot got pushed or skidded." },
  { id: 'jolt', title: 'Bumps and hits', unit: 'g', series: [['jolt', 'jolt']],
    caption: 'How hard the robot got jolted, from the IMU.  Speeding up and braking stay under about 0.5 g.  A spike over 1 g is the robot hitting something or getting hit.' },
  { id: 'turn', title: 'Turn rate', unit: '°/s', series: [['turn', 'turn rate']],
    caption: 'How fast the robot was turning.  A fast turn flings whatever the claw holds outward, and can make the wheels skid.' },
  { id: 'tilt', title: 'Tilt', unit: '°', series: [['tilt', 'tilt']],
    caption: 'How far the robot leaned off flat.  Driving onto a pin, a goal or another robot tips it a few degrees.' },
  { id: 'lift', title: 'Lift', unit: 'deg', series: [['lift', 'lift'], ['lift_tgt', 'target']],
    caption: 'Where the lift was (solid) and where the code wanted it (dashed).  The solid line should catch the dashed one within about a second - a long gap means the lift is slow or stuck.' },
  { id: 'arm', title: 'Arm', unit: 'deg', series: [['arm', 'arm'], ['arm_tgt', 'target']],
    caption: 'Where the arm was (solid) and where the code wanted it (dashed).  Same idea as the lift: the solid line should catch up quickly.' },
  { id: 'amps', title: 'Motor effort', unit: 'mA', series: [['drive_ma_l', 'drive L'], ['drive_ma_r', 'drive R'], ['lift_ma', 'lift'], ['arm_ma', 'arm']],
    caption: 'How hard each motor worked (current).  Short spikes when it speeds up are normal.  A long high stretch means it pushed against something; one drive side much higher than the other means rubbing.' },
  { id: 'limits', title: 'Motors at their limit', unit: 'motors', series: [['drive_lim', 'drive'], ['lift_lim', 'lift'], ['arm_lim', 'arm'], ['temp_lim', 'too hot']],
    caption: "How many motors were pushing as hard as they're allowed to.  A moment of it when the robot speeds up is normal; a long stretch means it's pushing against something, or the move asks for more than the motors have.  Too hot: a motor cutting its own power until it cools, so it's weaker." },
  { id: 'mech', title: 'Lift and arm motor speed', unit: 'rpm', series: [['lift_rpm', 'lift'], ['arm_rpm', 'arm']],
    caption: 'How fast the lift and arm motors turned.  A motor turning here while its Lift or Arm line stays flat means the sensor is loose.' },
  { id: 'battv', title: 'Battery voltage', unit: 'V', series: [['batt_mv', 'voltage']],
    caption: 'It dips every time the robot pushes hard - that is normal.  Staying under 11 V means the motors are getting noticeably weaker.' },
  { id: 'batta', title: 'Battery current', unit: 'A', series: [['batt_ma', 'current']],
    caption: 'How much the whole robot pulled from the battery.  Long high stretches drain it and heat the motors.' },
  { id: 'temps', title: 'Motor temperature', unit: '°C', series: [['t_drive', 'drive'], ['t_lift', 'lift'], ['t_arm', 'arm']],
    caption: 'The hottest motor in each group.  From 55°C motors cut their own power, so the robot gets weaker as it heats up.' },
  { id: 'claw', title: 'Claw sensor', unit: 'mm', series: [['claw_mm', 'distance']], clawBands: true,
    caption: 'What the claw distance sensor saw (shaded = claw closed).  Closed with a big reading means the pin is not in the claw.' },
  { id: 'battp', title: 'Battery charge', unit: '%', series: [['batt', 'charge']],
    caption: 'Under about 70%, autons run slower and land in different spots than when they were tuned.' },
  { id: 'joy', title: 'Joysticks', unit: '', series: [['joy_ly', 'forward'], ['joy_rx', 'turn']],
    caption: 'What the driver pushed on the sticks, -127 to 127.' },
  { id: 'pos', title: 'Position', unit: 'in', series: [['x', 'x'], ['y', 'y']],
    caption: 'Where the robot thought it was (odometry), in inches from the field center.  A sudden jump is a distance reset correcting it.' },
  { id: 'theta', title: 'Heading', unit: 'deg', series: [['theta', 'heading']],
    caption: 'Which way the robot thought it faced.  A sudden jump means the IMU reset, or a wall reset corrected it.' },
];
const PRESET = Object.fromEntries(PRESETS.map((p) => [p.id, p]));

// What "Look closer" starts with, by kind of part.  Turning charts on and off there is remembered per kind
const DEFAULT_CHARTS = { A: ['drive', 'lift', 'arm'], D: ['drive', 'battv', 'temps'], X: ['battv'], all: ['drive', 'battv', 'temps'] };

// The page's own checks.  The robot's limits are in include/subsystem/telemetry.hpp - hotC, battLowPct and sagV match it
const LIMITS = {
  hotC: 55, battLowPct: 70, sagV: 11,
  offIn: 2, offDeg: 5,             // an auton step ending this far from where it usually ends
  slowS: 0.25, slowFrac: 0.2,      // a step slower than usual by both of these
  spreadIn: 2, spreadDeg: 4,       // compare: runs this far apart at the end of a step
  spreadS: 0.3,                    // compare: a step whose time varies this much between runs
};

// ---------------------------------------------------------------------------
// What the robot's alerts mean.  re matches the text telemetry writes (telemetry.cpp, telemetry_checks.cpp,
// lift.cpp, dist_reset.cpp, autons.cpp).  title / why / fix / look can be functions of the match.
//   sev   'bad' - something broke or didn't work.  'warn' - worth a look
//   sub   what else to group repeats by (one finding per motor, say)
//   look  the charts "Show me" opens
// An alert nothing here matches still shows, split at " - " into what happened and the robot's hint.
// ---------------------------------------------------------------------------

const MOVE_KIND = { DRIVE: 'drive', TURN: 'turn', TURN_PT: 'turn', SWING: 'swing', PTP: 'drive-to-point', PP: 'path' };

const KB = [
  { id: 'missing', re: /^missing at start: (.+)/, sev: 'bad',
    title: (m) => `Not plugged in when the program started: ${m[1]}`,
    why: "These weren't connected at the start, so anything that uses them did nothing this run.",
    fix: 'Plug them in, and check the ports match config.cpp.' },
  { id: 'unplugged', re: /^(.+?) unplugged \(port (\d+)\)/, sev: 'bad', sub: (m) => m[1],
    title: (m) => `${m[1]} came unplugged (port ${m[2]})`,
    why: 'The brain lost it partway through, and it did nothing until the cable came back.',
    fix: 'Reseat the cable at both ends.  Look for a cable that gets pulled tight when the lift goes up, or a loose port.', look: ['amps'] },
  { id: 'slip', re: /^(.+?) slipping: /, sev: 'bad', sub: (m) => m[1],
    title: (m) => `${m[1]} spins faster than the rest of its side`,
    why: "Motors on one side are geared together, so they should all turn at the same speed.  One turning faster isn't driving the wheels - its shaft or pinion is slipping, so that side is weaker.",
    fix: (m) => `Check ${m[1]}'s shaft insert and pinion, and tighten its set screws.`, look: ['drive', 'amps'] },
  { id: 'weak', re: /^(.+?) not pulling: /, sev: 'bad', sub: (m) => m[1],
    title: (m) => `${m[1]} isn't helping the rest of its side`,
    why: "It used far less current than the motors next to it, so it's barely pushing.  Usually it has overheated and is cutting its own power, or it's broken.",
    fix: "Feel it.  Hot: let it cool.  Cool: swap the motor.", look: ['amps', 'temps'] },
  { id: 'rub', re: /^(.+?) working harder than its side/, sev: 'warn', sub: (m) => m[1],
    title: (m) => `${m[1]} works harder than the motors next to it`,
    why: 'It pulled more current than the rest of its side, so something makes it hard to turn.',
    fix: 'With the robot off, push it and feel for rubbing, a bent shaft or a tight bearing on that side.', look: ['amps'] },
  { id: 'drivestuck', re: /^drive pushing .* not moving/, sev: 'warn',
    title: "The drive pushed but the robot didn't move",
    why: "The motors had power but the wheels weren't turning - it drove into something or got hung up.",
    fix: 'The field map shows where.  In an auton, the path probably runs into a field element or the other robot.', look: ['drive', 'amps'] },
  { id: 'liftstuck', re: /^lift stuck at ([-\d.]+), (\S+) wants ([-\d.]+)/, sev: 'bad',
    title: (m) => `The lift got stuck on the way to ${m[2]}`,
    why: (m) => `It sat at ${m[1]} for over a second while it wanted ${m[3]}, pushing the whole time.  Something is in the way, or it can't lift what it's carrying.`,
    fix: 'Check what the lift was touching at that moment, and that nothing rubs along its travel.', look: ['lift', 'amps'] },
  { id: 'armstuck', re: /^arm stuck at ([-\d.]+), wants ([-\d.]+)/, sev: 'bad',
    title: 'The arm got stuck',
    why: (m) => `It sat at ${m[1]}° for over a second while it wanted ${m[2]}°, pushing the whole time.  Something is in the way.`,
    fix: 'Check what the arm hits at that angle - the lift, a cable, or a field element.', look: ['arm', 'amps'] },
  { id: 'sensor', re: /^(lift|arm) motor turning .* isn't moving/, sev: 'bad', sub: (m) => m[1],
    title: (m) => `The ${m[1]} sensor isn't following the ${m[1]}`,
    why: (m) => `The ${m[1]} motor turned but its rotation sensor didn't change, so the code thinks the ${m[1]} never moved and keeps pushing it.`,
    fix: "Check the rotation sensor's cable, and that its shaft is still in the sensor.", look: (m) => ['mech', m[1]] },
  { id: 'liftfight', re: /^lift motors turning opposite ways/, sev: 'bad',
    title: 'The two lift motors are fighting each other',
    why: 'They turned opposite ways, so they cancel out and heat up.',
    fix: "Flip LIFT_2's direction in config.cpp.", look: ['mech'] },
  { id: 'liftslow', re: /^lift wait timed out after (\d+) ms - lift ([-\d.]+) \(wants ([-\d.]+)\)\s+arm ([-\d.]+) \(wants ([-\d.]+)\)\s*(\S*)/, sev: 'warn',
    title: (m) => `The lift was too slow${m[6] ? ` getting to ${m[6]}` : ''}`,
    why: (m) => `The auton waited ${(m[1] / 1000).toFixed(1)} s for it, then moved on with the lift at ${m[2]} of ${m[3]}.  The next move started early, so a score right after it might miss.`,
    fix: 'Usually a low battery, or the lift carrying a lot.  On a full battery, check the Lift chart for rubbing, or give the wait more time.', look: ['lift', 'arm'] },
  { id: 'clawwait', re: /^claw autoclose timed out/, sev: 'warn',
    title: 'The claw never saw a pin to grab',
    why: 'It waited for its distance sensor to see a pin, then gave up.',
    fix: 'Check the robot actually reached the pin (field map), and that the claw sensor points where the pin sits.', look: ['claw'] },
  { id: 'clawdrop', re: /^claw dropped its pin/, sev: 'bad',
    title: 'The claw dropped its pin',
    why: 'The claw was still closed, but its sensor stopped seeing the pin - it slipped out.',
    fix: 'Check the grip and how hard the claw closes, and what the robot was doing at that moment.', look: ['claw'] },
  { id: 'battlow', re: /^battery low: (\d+)%/, sev: 'warn',
    title: (m) => `The auton started on a low battery (${m[1]}%)`,
    why: 'Under about 70% the motors are weaker, so moves are slower and end in slightly different spots than when the auton was tuned.',
    fix: 'Swap to a charged battery before running autons you care about.', look: ['battv'] },
  { id: 'sag', re: /^battery sagging to (\d+) mV/, sev: 'warn',
    title: (m) => `Battery voltage dropped to ${(m[1] / 1000).toFixed(1)} V`,
    why: 'Voltage dips when everything pushes hard at once.  This low, every motor is weaker for that moment.',
    fix: 'Use a fuller battery.  If it happens on a full one, something pulls too hard - look for a stuck mechanism.', look: ['battv', 'amps'] },
  { id: 'hot', re: /^(.+?) hot: (\d+)C/, sev: 'warn', sub: (m) => m[1],
    title: (m) => `${m[1]} got hot (${m[2]}°C)`,
    why: 'From 55°C motors cut their own power, so that part of the robot gets weaker until it cools down.',
    fix: 'Let it cool between runs.  If it heats up fast, something makes it work too hard - feel for rubbing.', look: ['temps', 'amps'] },
  { id: 'imu', re: /^IMU recalibrating/, sev: 'bad',
    title: 'The IMU reset itself partway through',
    why: 'It lost power or got hit hard and started over, so the heading was wrong from then on - every turn after this goes to the wrong angle.',
    fix: 'Check the IMU cable and mount.  Keep it away from motors and cushion it.', look: ['theta'] },
  { id: 'stall', re: /^code stalled (\d+) ms/, sev: 'warn',
    title: (m) => `The code froze for ${m[1]} ms`,
    why: "The program stopped running for a moment, so nothing updated - not the drive, the lift or the sensors.",
    fix: 'Look for a loop with no pros::delay, or code that waits on something.  Check what changed in the code since it last ran smoothly.' },
  { id: 'comp', re: /^competition switch \/ field cable unplugged/, sev: 'bad',
    title: 'The field cable came out',
    why: 'The robot lost its connection to the field controller or competition switch.',
    fix: 'Push the cable all the way into the controller and keep it from getting tugged.' },
  { id: 'ctrl', re: /^controller disconnected/, sev: 'bad',
    title: 'The controller lost connection',
    why: 'The robot stopped hearing the controller, so driving stopped until it came back.',
    fix: "Check the controller's battery and the radio link." },
  { id: 'faroff', re: /^stop (\d+) far off: (\S+) ended ([\d.]+) (\S+) from target/, sev: 'warn',
    title: (m) => `A ${MOVE_KIND[m[2]] || m[2].toLowerCase()} move stopped ${m[3]} ${m[4] === 'deg' ? '°' : 'in'} away from its target`,
    why: 'It came to rest well short of (or past) where it was going - the move ran out of time, or the robot ran into something.  Every step after it starts from the wrong spot.',
    fix: 'Look at the Move error chart there.  If it levels off above 0, give the move more time or find what blocks it.', look: ['err', 'drive'] },
  { id: 'wall', re: /^wall reset snapped theta ([-\d.]+) -> ([-\d.]+)/, sev: 'warn',
    title: (m) => `Squaring on the wall corrected the heading by ${Math.abs(angDiff(+m[2], +m[1])).toFixed(1)}°`,
    why: 'That is how far the heading had drifted before the robot hit the wall.',
    fix: 'A degree or two is normal.  More than that, check the IMU mount, or look for a hit earlier in the run.', look: ['theta'] },
  { id: 'distmove', re: /^dist (?:reset )?(\S+?) moved (?:odom|\w) ([+-]?[\d.]+) in/, sev: 'warn', sub: (m) => m[1],
    title: (m) => `The ${m[1]} distance sensor moved the robot's position by ${Math.abs(m[2]).toFixed(1)} in`,
    why: "A distance reset corrected where the robot thinks it is by a lot.  Either the position had drifted that far, or the sensor saw something that isn't the wall.",
    fix: 'Same spot every run: the position drifts before it (check the tracking wheel).  Only sometimes: the sensor probably saw a robot or a game piece.', look: ['pos'] },
  { id: 'distbad', re: /^dist reset (\S+): threw out/, sev: 'warn', sub: (m) => m[1],
    title: (m) => `The ${m[1]} distance sensor read too far off to use`,
    why: 'Its reading disagreed with where the robot thought it was by too much, so the reset ignored it and kept the old position.',
    fix: 'Fine once in a while.  If it happens every run, aim the sensor at a clear stretch of wall.', look: ['pos'] },
  { id: 'distnone', re: /^dist (\S+): no reading/, sev: 'warn', sub: (m) => m[1],
    title: (m) => `The ${m[1]} distance sensor saw nothing`,
    why: "There was no wall in range, so the position wasn't corrected.",
    fix: 'Check that the sensor faces the wall at that point, and that it is plugged in.', look: ['pos'] },
];

const EXPLAINED = new Map();
function explain(msg) {
  let x = EXPLAINED.get(msg);
  if (x) return x;
  for (const k of KB) {
    const m = k.re.exec(msg);
    if (!m) continue;
    const v = (f) => (typeof f === 'function' ? f(m) : f);
    x = { sev: k.sev, key: `${k.id}|${k.sub ? k.sub(m) : ''}`, title: v(k.title), why: v(k.why), fix: v(k.fix) || '', look: v(k.look) || [] };
    break;
  }
  if (!x) {
    const [head, ...rest] = msg.split(' - ');
    x = { sev: 'warn', key: `?|${head.replace(/-?\d+(\.\d+)?/g, '#')}`, title: head, why: rest.length ? `The robot's hint: ${rest.join(' - ')}.` : '', fix: '', look: [] };
  }
  EXPLAINED.set(msg, x);
  return x;
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

const store = {
  get(k, d) {
    try { const v = localStorage.getItem(`rv.${k}`); return v === null ? d : JSON.parse(v); } catch { return d; }
  },
  set(k, v) { try { localStorage.setItem(`rv.${k}`, JSON.stringify(v)); } catch { /* private mode */ } },
};

const S = {
  list: null, version: '', seen: new Set(), fresh: new Set(), cache: new Map(), stratCache: new Map(), token: 0,
  view: 'run', run: null, part: null, search: '', eventsAll: false, routing: false, shownHash: null,
  charts: store.get('charts2', {}),  // kind of part -> chart ids "Look closer" shows
  spikes: store.get('spikes', { on: false, level: 'med' }),
  cmp: { sig: store.get('cmpSig', null), on: store.get('cmpOn', {}), cols: store.get('cmpCols', ['vl', 'err1', 'lift', 'arm']) },
  group: null, fields: [], listEl: null,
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

// a - b as the shortest turn, -180 to 180
const angDiff = (a, b) => ((((a - b) % 360) + 540) % 360) - 180;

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
const med = (arr) => { const v = arr.filter(finite); return v.length ? medianOf(v) : NaN; };
const nn = (v) => (v === null || v === undefined ? NaN : +v);
const stepRef = (n, name) => `step ${n} “${name}”`;

function joinList(items) {
  if (items.length < 2) return items.join('');
  return `${items.slice(0, -1).join(', ')} and ${items[items.length - 1]}`;
}

const sevIcon = (sev) => h('span', { class: `sev-icon ${sev}`, 'aria-label': sev === 'bad' ? 'problem' : sev === 'warn' ? 'worth a look' : 'fine' },
  sev === 'bad' ? '!!' : sev === 'warn' ? '▲' : '✓');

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
    const named = p.events.find((e) => e.type === 'NAME');
    p.name = named ? named.msg.trim() || null : null;
  });
  const built = events.find((e) => e.type === 'BUILD');
  const bm = built && /^built (.*?)\s+(\d+)\s*$/.exec(built.msg);

  const cols = {};
  for (const k of keys) cols[k] = Float64Array.from(tmp[k]);
  const run = {
    name, t: Float64Array.from(t), cols, ...text_, events, parts,
    build: bm ? { at: bm[1], id: +bm[2] } : null,
    t0: rows.length ? rows[0].t : 0, t1: rows.length ? rows[rows.length - 1].t : 1,
    spikeCache: new Map(),
  };
  deriveCols(run);
  for (const p of parts) p.moves = partMoves(run, p);
  return run;
}

// Every auton motion in a part, from its MOVE line (telemetry.cpp watchMoves): where it started (fx, fy, fth),
// where it was sent (tx, ty, th - NaN for what that motion doesn't have: a turn has no spot), and where it came to
// rest (ex, ey, eth at t1) - its STOP line, or where the next move took over, or the end of the part
const MOVE_RE = /^(\w+) to (\S+),(\S+) hdg (\S+)\s+from ([-\d.]+),([-\d.]+),([-\d.]+)(?:\s+\((?:turn )?([-\d.]+))?/;
function partMoves(run, p) {
  const evs = p.events, out = [];
  evs.forEach((e, k) => {
    const m = e.type === 'MOVE' && MOVE_RE.exec(e.msg);
    if (!m) return;
    const mv = { t: e.t, k, mode: m[1], tx: toNum(m[2]), ty: toNum(m[3]), th: toNum(m[4]),
      fx: toNum(m[5]), fy: toNum(m[6]), fth: toNum(m[7]), amount: toNum(m[8]) };
    if (mv.mode === 'DRIVE') mv.th = NaN;  // a straight drive's heading is just where it started pointed
    out.push(mv);
  });
  const i = p.s1 - 1, c = run.cols;
  const last = c.x && i >= p.s0 ? { t: p.t1, x: c.x[i], y: c.y[i], theta: c.theta ? c.theta[i] : NaN } : { t: p.t1, x: NaN, y: NaN, theta: NaN };
  out.forEach((mv, j) => {
    const next = out[j + 1];
    const stop = evs.find((e, k) => k > mv.k && (!next || k < next.k) && e.type === 'STOP');
    const end = stop || (next ? { t: next.t, x: next.fx, y: next.fy, theta: next.fth } : last);
    Object.assign(mv, { t1: end.t, ex: end.x, ey: end.y, eth: end.theta, stopped: !!stop, k: undefined });
    mv.miss = moveMiss(mv, end.x, end.y, end.theta);
  });
  return out;
}

// How far a pose is from a move's target.  dist: inches to the spot.  along: + past it, - short of it, along the
// line from where the move started.  side: + right of that line, - left (facing the way it travelled).
// deg: + turned past the heading it was sent to, - short of it
function moveMiss(mv, x, y, theta) {
  const out = { dist: NaN, along: NaN, side: NaN, deg: NaN };
  if (finite(mv.tx) && finite(mv.ty) && finite(x) && finite(y)) {
    const dx = x - mv.tx, dy = y - mv.ty, lx = mv.tx - mv.fx, ly = mv.ty - mv.fy, len = Math.hypot(lx, ly);
    out.dist = Math.hypot(dx, dy);
    if (len >= 1) {
      out.along = (dx * lx + dy * ly) / len;
      out.side = (dx * ly - dy * lx) / len;  // theta 0 is +y, clockwise: right of (ux, uy) is (uy, -ux)
    }
  }
  if (finite(mv.th) && finite(theta)) {
    const off = angDiff(theta, mv.th), dir = finite(mv.amount) && mv.amount !== 0 ? Math.sign(mv.amount) : Math.sign(angDiff(mv.th, mv.fth)) || 1;
    out.deg = off * dir;
  }
  return out;
}

// "3.1 in short of it and 0.6 in to the left" - where a move came to rest against where it was sent
function missText(mv) {
  const m = mv.miss, bits = [];
  if (finite(m.along) && Math.abs(m.along) >= 0.3) bits.push(`${Math.abs(m.along).toFixed(1)} in ${m.along > 0 ? 'past' : 'short of'} it`);
  if (finite(m.side) && Math.abs(m.side) >= 0.3) bits.push(`${Math.abs(m.side).toFixed(1)} in to the ${m.side > 0 ? 'right' : 'left'}`);
  if (!bits.length && finite(m.dist)) bits.push(m.dist < 0.3 ? 'right on it' : `${m.dist.toFixed(1)} in from it`);
  if (finite(m.deg)) bits.push(Math.abs(m.deg) < 0.3 ? 'pointed right at its heading' : `${Math.abs(m.deg).toFixed(1)}° ${m.deg > 0 ? 'past' : 'short of'} its heading`);
  return joinList(bits);
}

const moveTarget = (mv) => [finite(mv.tx) ? `(${fmtNum(mv.tx, 1)}, ${fmtNum(mv.ty, 1)})` : null, finite(mv.th) ? `facing ${fmtHeading(mv.th)}` : null].filter(Boolean).join(' ');

// "drive to (12.3, -48.0) from (0.0, 0.0) - came to rest 3.1 in short of it" - one move in words
function moveText(mv) {
  const kind = MOVE_KIND[mv.mode] || mv.mode.toLowerCase();
  const told = mv.mode === 'DRIVE' && finite(mv.amount) ? `, told to ${mv.amount < 0 ? 'back up' : 'go'} ${fmtNum(Math.abs(mv.amount), 1)} in` : /TURN|SWING/.test(mv.mode) && finite(mv.amount) ? `, told to turn ${fmtNum(mv.amount, 1)}°` : '';
  const how = missText(mv);
  return `${kind} to ${moveTarget(mv) || 'its target'} from (${fmtNum(mv.fx, 1)}, ${fmtNum(mv.fy, 1)})${told}${how ? ` - ${mv.stopped ? 'came to rest' : 'the next move took over'} ${how}` : ''}`;
}

// The move going on at t: the last one started by then, while it was still going or just after it stopped
function moveAt(p, t) {
  if (!p || !p.moves) return null;
  let out = null;
  for (const mv of p.moves) if (mv.t <= t + 1e-6) out = mv;
  return out && t <= out.t1 + 0.05 ? out : null;
}

// Columns worked out from the logged ones: speed and sideways speed and turn rate from odometry, and tilt from the
// IMU's pitch and roll.  A distance or wall reset sets odom in one jump - those moments are left out, since the
// robot didn't move
function deriveCols(run) {
  const c = run.cols, t = run.t, n = t.length;
  if (c.x && c.y && c.theta) {
    const speed = new Float64Array(n).fill(NaN), side = new Float64Array(n).fill(NaN), turn = new Float64Array(n).fill(NaN);
    const resets = run.events.filter((e) => e.type === 'DIST' || (e.type === 'ALERT' && /^(dist (reset )?\S+ moved|wall reset)/.test(e.msg)))
      .map((e) => e.t);
    let r = 0;
    for (let i = 1; i < n; i++) {
      const dt = t[i] - t[i - 1];
      if (!(dt > 0 && dt <= 0.25)) continue;
      while (r < resets.length && resets[r] <= t[i - 1]) r++;
      if (r < resets.length && resets[r] <= t[i]) continue;
      const dth = angDiff(c.theta[i], c.theta[i - 1]);
      const dx = c.x[i] - c.x[i - 1], dy = c.y[i] - c.y[i - 1];
      if (finite(dth)) turn[i] = Math.abs(dth) / dt;
      if (!finite(dx) || !finite(dy) || !finite(dth) || Math.hypot(dx, dy) > 6) continue;
      // theta 0 faces +y and turns clockwise: forward is (sin, cos), the robot's right is (cos, -sin)
      const th = ((c.theta[i - 1] + dth / 2) * Math.PI) / 180;
      speed[i] = Math.abs(dx * Math.sin(th) + dy * Math.cos(th)) / dt;
      side[i] = Math.abs(dx * Math.cos(th) - dy * Math.sin(th)) / dt;
    }
    Object.assign(c, { speed, side_v: side, turn });
  }
  if (c.pitch && c.roll) {
    // Resting tilt is whatever it reads most of the time - a crooked IMU mount isn't tipping
    const bp = med(Array.from(c.pitch)), br = med(Array.from(c.roll));
    c.tilt = Float64Array.from(c.pitch, (p, i) => Math.hypot(p - bp, c.roll[i] - br));
  }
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

function getStrat(name) {
  const info = S.list && S.list.runs.find((r) => r.name === name);
  const key = info ? `${info.size}:${info.mtime}` : '';
  const hit = S.stratCache.get(name);
  if (hit && hit.key === key) return hit.promise;
  const promise = fetch(`api/strat?name=${encodeURIComponent(name)}`, { cache: 'no-store' })
    .then((r) => (r.ok ? r.json() : {}))
    .catch(() => ({}));
  S.stratCache.set(name, { key, promise });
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
// Checking an auton against its other runs.  Two parts are the same auton when their steps have the same names,
// numbers aside - so moving a point from (23, -34) to (24, -34) still counts as the same auton.  Works on a short
// form both the run list (runviewer.py's summary) and a loaded log can give:
//   { dur, scores, steps: [{ name, t (s into the part), x, y, theta }], end: [x, y, theta] }
// ---------------------------------------------------------------------------

const stepSig = (names) => names.map((n) => n.replace(/-?\d+(\.\d+)?/g, '#').trim()).join('|');

function partSig(q) {  // q: a part from the run list
  if (q.sig === undefined) q.sig = q.mode === 'A' && Array.isArray(q.steps) && q.steps.length ? stepSig(q.steps.map((s) => s[0])) : '';
  return q.sig;
}

// m: what runviewer.py measured in the step (step_metrics there) - null for logs it hasn't summarized
function shortFromSummary(q) {
  return {
    dur: q.t1 - q.t0, scores: q.scores,
    steps: (Array.isArray(q.steps) ? q.steps : []).map(([name, t, x, y, theta, m]) => ({ name, t, x: nn(x), y: nn(y), theta: nn(theta), m: m || null })),
    end: (q.end || [null, null, null]).map(nn),
  };
}

function shortFromRun(run, p) {
  const i = p.s1 - 1, c = run.cols;
  const info = S.list && S.list.runs.find((r) => r.name === run.name);
  const q = info && info.parts[p.i];
  const ms = q && Array.isArray(q.steps) && q.steps.length === p.steps.length ? q.steps.map((s) => s[5] || null) : [];
  return {
    dur: p.dur, scores: p.scores.length,
    steps: p.steps.map((s, k) => ({ name: s.name, t: s.t - p.t0, x: s.x, y: s.y, theta: s.theta, m: ms[k] || null })),
    end: c.x && i >= p.s0 ? [c.x[i], c.y[i], c.theta ? c.theta[i] : NaN] : [NaN, NaN, NaN],
  };
}

// Up to 6 other runs of the same auton from the run list, newest first.  Once there are 2 that ran the same code
// as this run (the same build), only those - changing the code changes where the auton goes.  out.code counts the
// ones picked by code: same, other, unknown (a log from before the build was logged), and left (other code left out)
function autonHistory(runName, partIndex, sig) {
  const out = [];
  out.code = { same: 0, other: 0, unknown: 0, left: 0 };
  if (!S.list || !sig) return out;
  const me = S.list.runs.find((r) => r.name === runName);
  const mine = me && me.build ? me.build.id : null;
  const all = [];
  for (const r of S.list.runs) {
    r.parts.forEach((q, i) => {
      if ((r.name === runName && i === partIndex) || partSig(q) !== sig) return;
      const code = mine === null || !r.build ? 'unknown' : r.build.id === mine ? 'same' : 'other';
      all.push({ run: r.name, part: i, code, ...shortFromSummary(q) });
    });
  }
  const same = all.filter((x) => x.code === 'same');
  const picked = (same.length >= 2 ? same : all).slice(0, 6);
  out.push(...picked);
  for (const x of picked) out.code[x.code]++;
  if (same.length >= 2) out.code.left = all.length - same.length;
  return out;
}

// " - all running the same code as this one" - which code the runs it's compared with ran
function codeNote(code) {
  if (!code || (!code.same && !code.other)) return '';
  if (!code.other) return `, all running the same code as this one${code.left ? ` (${plural(code.left, 'run')} of other or unknown code left out)` : ''}`;
  const n = code.same + code.other + code.unknown;
  return `.  ${code.other === n ? 'They all' : `${code.other} of them`} ran different code, so some differences may just be the code change`;
}

// "Nov 28 14:03" from the robot's "Nov 28 2026 14:03:12"
function fmtBuild(b) {
  const m = b && /^(\w+)\s+(\d+)\s+\d+\s+(\d+:\d+)/.exec(b.at);
  return m ? `${m[1]} ${m[2]} ${m[3]}` : b ? b.at : '';
}

// Each step's start and end - when, and where it started and ended up
function stepSpans(q) {
  return q.steps.map((s, i) => {
    const next = q.steps[i + 1];
    const end = next ? [next.x, next.y, next.theta] : q.end;
    return { t0: s.t, t1: next ? next.t : q.dur, sx: s.x, sy: s.y, x: end[0], y: end[1], theta: end[2] };
  });
}

const offText = (r) => `${r.off.toFixed(1)} in${r.offDeg > LIMITS.offDeg ? ` and ${r.offDeg.toFixed(0)}°` : ''}`;

// Step-by-step against the usual (the median of the other runs), and what's worth saying about it.  Times in the
// findings are seconds into the part
function autonReport(own, hist) {
  const mine = stepSpans(own);
  const same = hist.filter((q) => q.steps.length === own.steps.length);
  const theirs = same.map(stepSpans);
  // How far off the robot was going into the first step - after that, each step starts where the last one ended
  let prev = theirs.length && own.steps.length
    ? { dx: own.steps[0].x - med(theirs.map((q) => q[0].sx)), dy: own.steps[0].y - med(theirs.map((q) => q[0].sy)), dth: 0 }
    : null;
  const rows = mine.map((m, i) => {
    const r = { i, n: i + 1, name: own.steps[i].name, t0: m.t0, t1: m.t1, d: m.t1 - m.t0,
      usual: NaN, sx: NaN, sy: NaN, off: NaN, offDeg: NaN, slow: false, quick: false, drift: false, worse: false };
    if (!theirs.length) return r;
    r.usual = med(theirs.map((q) => q[i].t1 - q[i].t0));
    r.sx = med(theirs.map((q) => q[i].sx));
    r.sy = med(theirs.map((q) => q[i].sy));
    const dx = m.x - med(theirs.map((q) => q[i].x)), dy = m.y - med(theirs.map((q) => q[i].y));
    const dth = med(theirs.map((q) => angDiff(m.theta, q[i].theta)));
    r.off = Math.hypot(dx, dy);
    r.offDeg = Math.abs(dth);
    const margin = Math.max(LIMITS.slowS, LIMITS.slowFrac * r.usual);
    r.slow = r.d - r.usual > margin;
    r.quick = r.usual - r.d > margin;
    r.drift = r.off > LIMITS.offIn || r.offDeg > LIMITS.offDeg;
    // worse: this step itself moved the robot off (not just carried on from an earlier step that did)
    const addIn = prev && finite(prev.dx) ? Math.hypot(dx - prev.dx, dy - prev.dy) : r.off;
    const addDeg = prev && finite(prev.dth) ? Math.abs(dth - prev.dth) : r.offDeg;
    r.worse = r.drift && (addIn > LIMITS.offIn || addDeg > LIMITS.offDeg);
    r.causes = r.worse ? offCauses(i, own, same) : [];
    prev = { dx, dy, dth };
    return r;
  });
  const n = theirs.length;
  const rep = {
    n, rows, findings: [], own, same, code: hist.code,
    usualDur: n ? med(hist.map((q) => q.dur)) : NaN,
    usualScores: n ? Math.round(med(hist.map((q) => q.scores))) : NaN,
  };
  if (n < 2) return rep;  // one other run isn't enough to call anything "usual"
  const F = rep.findings;

  const drift = rows.find((r) => r.worse) || rows.find((r) => r.drift);
  if (drift) {
    const later = rows.slice(drift.i + 1).reduce((mx, r) => Math.max(mx, finite(r.off) ? r.off : 0), 0);
    const after = drift.i === rows.length - 1
      ? 'It was the last step, so the auton finished somewhere different from usual.'
      : `Every step after it started from the wrong place${later > drift.off + 1 ? `, and by the end the robot was ${later.toFixed(1)} in off` : ''}.  If this run went wrong, it most likely started here.`;
    const cs = drift.causes.length ? drift.causes : offCauses(drift.i, own, same);
    const also = cs.slice(1, 3);
    const stopCause = cs.find((c) => c.id === 'blocked' || c.id === 'short');
    if (stopCause && cs.indexOf(stopCause) > 2) also.push(stopCause);
    const measured = own.steps[drift.i] && own.steps[drift.i].m;
    F.push({
      sev: 'warn', key: 'drift', step: drift.i, look: [...new Set(['drive', 'err', 'pos', ...cs.flatMap((c) => c.look)])], times: [{ t: drift.t0, t1: drift.t1 }],
      title: `${stepRef(drift.n, drift.name).replace(/^s/, 'S')} ended ${offText(drift)} from where it usually ends`,
      lead: cs.length ? 'Likely why' : null,
      why: cs.length ? `${cs[0].text}${also.length ? `  Also: ${joinList(also.map((c) => c.brief))}.` : ''}  ${after}`
        : `${measured ? NOTHING_OFF : ''}${after}`,
      fix: cs.length ? cs[0].fix : 'Check the robot starts in exactly the same spot every run - a line on the tile or a jig helps.  Then click that step in the table below for its charts.',
    });
  }

  const slow = rows.filter((r) => r.slow).sort((p, q) => (q.d - q.usual) - (p.d - p.usual));
  const extra = own.dur - rep.usualDur;
  if (slow.length || extra > Math.max(0.5, 0.08 * rep.usualDur)) {
    const list = joinList(slow.slice(0, 3).map((r) => `${stepRef(r.n, r.name)} (+${(r.d - r.usual).toFixed(1)} s)`));
    const cause = 'Something held it up there - a move slow to settle, waiting on the lift, or the robot got blocked.';
    const longer = extra > 0.3;
    F.push({
      sev: 'warn', key: 'slow', look: ['drive', 'err', 'lift'], times: slow.slice(0, 3).map((r) => ({ t: r.t0, t1: r.t1 })),
      title: longer ? `The auton took ${extra.toFixed(1)} s longer than usual (${fmtTime(own.dur)}, usually ${fmtTime(rep.usualDur)})`
        : slow.length === 1 ? `${stepRef(slow[0].n, slow[0].name).replace(/^s/, 'S')} was slower than usual` : `${slow.length} steps were slower than usual`,
      why: !slow.length ? 'No single step stands out - everything was a little slower, which usually means a weaker battery.'
        : longer ? `Most of it was ${list}.  ${cause}`
          : slow.length === 1 ? `It took ${fmtTime(slow[0].d)} - usually ${fmtTime(slow[0].usual)}.  ${cause}  Other steps made up for it, so the whole auton took about as long as usual.`
            : `${list[0].toUpperCase()}${list.slice(1)}.  ${cause}  Other steps made up for it, so the whole auton took about as long as usual.`,
      fix: slow.length ? 'Click the slow step in the table below to see its charts.' : 'Run it again on a charged battery.',
    });
  }

  if (finite(rep.usualScores) && own.scores < rep.usualScores) {
    F.push({
      sev: 'bad', key: 'scores', look: ['lift', 'claw'], times: [],
      title: `Scored ${own.scores} - this auton usually scores ${rep.usualScores}`,
      why: "A score it normally gets didn't happen.  The other findings here and the step table show where this run went differently.",
      fix: 'Find the step where that score usually happens and look at what the lift and claw did.',
    });
  }
  return rep;
}

// ---------------------------------------------------------------------------
// Why a step ended somewhere other than usual.  Odometry is where the robot thinks it is, so a step ends somewhere
// new when the move didn't finish, something shoved the robot, a reset corrected odom, or the robot set off pointed
// differently.  runviewer.py measures each step (step_metrics there); this compares one run's step with the same
// step in the other runs.  Strongest first; each says what happened (text), in a few words (brief), what to try
// (fix) and which charts show it (look)
// ---------------------------------------------------------------------------

const OFF = {
  stopIn: 2, stopDeg: 3,   // a move coming to rest this far from its target - the robot's stopErrIn / stopErrDeg
  fixIn: 1.5, wallDeg: 3,  // a distance reset moving odom this far / a wall reset turning the heading this far
  joltG: 0.8,              // a jolt this hard is a hit, not speeding up or braking
  slideIn: 1, tiltDeg: 4, pushS: 0.3,
  headDeg: 2,              // going into a straight drive pointed this far off usual
  battPct: 10, topFrac: 0.15,
  limS: 0.3,               // the drive at its current limit this long in one step
  aimIn: 2,                // a drive to a point sent this far from where it went in the other runs...
  aimDriveIn: 0.75,        // ...or a straight drive told to go this much farther or less far - the code changed
};
const INCHES = new Set(['DRIVE', 'PTP', 'PP']);
const NOTHING_OFF = "Nothing the robot measured stands out in that step: no hit or slide, it didn't stop short or push against anything, and no reset moved it.  That leaves what odometry can't see - where the robot was placed at the start, or wheels spinning in place (the encoders count that as distance).  ";

function offCauses(i, own, theirs) {
  const step = own.steps[i];
  const m = step && step.m;
  if (!m) return [];
  const v = (k) => nn(m[k]);
  const u = (k) => med(theirs.map((q) => (q.steps[i] && q.steps[i].m ? nn(q.steps[i].m[k]) : NaN)));
  const out = [];
  const add = (id, score, brief, text, fix, look) => out.push({ id, score, brief, text, fix, look });

  if (Array.isArray(m.stop) && finite(nn(m.stop[1]))) {
    const [mode, err] = m.stop;
    const inches = INCHES.has(mode), lim = inches ? OFF.stopIn : OFF.stopDeg, unit = inches ? ' in' : '°';
    const us = med(theirs.map((q) => (q.steps[i] && q.steps[i].m && Array.isArray(q.steps[i].m.stop) ? nn(q.steps[i].m.stop[1]) : NaN)));
    if (err > lim && (!finite(us) || err - us >= (inches ? 1 : 2))) {
      const push = v('push');
      const usual = finite(us) ? ` (usually ${us.toFixed(1)}${unit})` : '';
      if (push >= OFF.pushS) {
        add('blocked', err / lim + 0.5, `blocked - stopped ${err.toFixed(1)}${unit} short`,
          `Something blocked it: it pushed for ${push.toFixed(1)} s without the wheels turning, and came to rest ${err.toFixed(1)}${unit} from its target${usual}.`,
          'Look at that spot on the field map for what was in the way - a field element, a game piece or the other robot.', ['err', 'amps']);
      } else {
        add('short', err / lim, `stopped ${err.toFixed(1)}${unit} from its target`,
          `The move ended before it got there: it came to rest ${err.toFixed(1)}${unit} from its target${usual}, without pushing against anything.`,
          "Give that move more time, or loosen its exit conditions.  If it only happens on a low battery, it needs more push near the end of the move.", ['err', 'drive']);
      }
    }
  }
  // Where the move was sent.  A straight drive goes a set distance from wherever it starts, and point-to-point and
  // pure pursuit go to a spot on the field - so a different distance or spot means the code sent it somewhere else
  const aim = Array.isArray(m.aim) ? m.aim : null;
  const aims = aim ? theirs.map((q) => q.steps[i] && q.steps[i].m && q.steps[i].m.aim).filter((a) => Array.isArray(a) && a[0] === aim[0]) : [];
  if (aims.length >= 2 && aim[0] === 'DRIVE' && finite(nn(aim[3]))) {
    const go = nn(aim[3]), ug = med(aims.map((a) => nn(a[3])));
    if (finite(ug) && Math.abs(go - ug) >= OFF.aimDriveIn) {
      add('aim', Math.abs(go - ug) / OFF.aimDriveIn + 0.3, `told to drive ${Math.abs(go).toFixed(1)} in (usually ${Math.abs(ug).toFixed(1)})`,
        `The code told its last drive to go ${go.toFixed(1)} in - in the other runs, ${ug.toFixed(1)} in.  It was sent ${Math.abs(go - ug).toFixed(1)} in ${Math.abs(go) > Math.abs(ug) ? 'farther' : 'less far'}, so it ended somewhere else even though the drive did what it was told.`,
        "If you changed that drive on purpose, that's why - compare against runs of the new code.  If you didn't, check what the code works the distance out from.", ['pos']);
    }
  } else if (aims.length >= 2 && (aim[0] === 'PTP' || aim[0] === 'PP')) {
    const ux = med(aims.map((a) => nn(a[1]))), uy = med(aims.map((a) => nn(a[2])));
    const d = Math.hypot(nn(aim[1]) - ux, nn(aim[2]) - uy);
    if (d >= OFF.aimIn) {
      add('aim', d / OFF.aimIn + 0.3, `sent to a spot ${d.toFixed(1)} in from usual`,
        `Its last ${MOVE_KIND[aim[0]]} move was headed for (${fmtNum(nn(aim[1]), 1)}, ${fmtNum(nn(aim[2]), 1)}) - in the other runs, (${ux.toFixed(1)}, ${uy.toFixed(1)}).  That's a fixed spot on the field, so the code sent it somewhere else.`,
        "If you changed that point on purpose, that's why - compare against runs of the new code.  If you didn't, check what the code works the point out from.", ['pos']);
    }
  }
  const fix = v('fix'), uf = u('fix');
  if (fix >= OFF.fixIn && (!finite(uf) || fix - uf >= 1)) {
    add('reset', fix / OFF.fixIn, `a distance reset moved it ${fix.toFixed(1)} in`,
      `A distance reset here moved odometry ${fix.toFixed(1)} in${finite(uf) ? ` (usually ${uf.toFixed(1)})` : ''}, so the robot wasn't where it thought it was going into it.  Something earlier moved it without odometry noticing, or the sensor saw something that isn't the wall.`,
      'Look at the steps before this one for a hit or a slide.  If there is none, the sensor probably saw a robot or a game piece - check what it points at here.', ['pos', 'jolt']);
  }
  const wall = v('wall'), uw = u('wall');
  if (wall >= OFF.wallDeg && (!finite(uw) || wall - uw >= 2)) {
    add('wall', wall / OFF.wallDeg, `the wall reset turned it ${wall.toFixed(0)}°`,
      `Squaring on the wall turned the heading ${wall.toFixed(1)}°${finite(uw) ? ` (usually ${uw.toFixed(1)}°)` : ''} - the heading had drifted that far before it.`,
      'Look for a hit earlier in the run, and check the IMU is mounted solidly.', ['theta', 'jolt']);
  }
  const jolt = v('jolt'), uj = u('jolt');
  if (jolt >= OFF.joltG && (!finite(uj) || jolt >= 1.5 * uj)) {
    add('hit', jolt / OFF.joltG, `hit something (${jolt.toFixed(1)} g jolt)`,
      `It took a ${jolt.toFixed(1)} g jolt${finite(uj) ? ` (usually ${uj.toFixed(1)} g at most)` : ''} - it hit something, or something hit it.`,
      'Check what is at that spot on the field map - a field element, a game piece or the other robot.', ['jolt', 'motion']);
  }
  const slide = v('slide'), usl = u('slide');
  if (slide >= OFF.slideIn && (!finite(usl) || slide - usl >= 0.75)) {
    add('slide', slide / OFF.slideIn, `slid ${slide.toFixed(1)} in sideways`,
      `It slid ${slide.toFixed(1)} in sideways${finite(usl) ? ` (usually ${usl.toFixed(1)})` : ''}.  A tank drive can't drive sideways, so it got pushed or the wheels skidded.`,
      'If nothing hit it, slow that move or turn down so the wheels keep their grip.', ['motion', 'turn']);
  }
  const tilt = v('tilt'), ut = u('tilt');
  if (tilt >= OFF.tiltDeg && (!finite(ut) || tilt - ut >= 3)) {
    add('tilt', tilt / OFF.tiltDeg, `tipped ${tilt.toFixed(0)}°`, `It tipped ${tilt.toFixed(0)}° - it drove up onto something.`,
      'Check the field map for what is on its path there.', ['tilt']);
  }
  const push = v('push'), up = u('push');
  if (!out.some((c) => c.id === 'blocked') && push >= OFF.pushS && (!finite(up) || push - up >= 0.25)) {
    add('push', push / OFF.pushS, `pushed ${push.toFixed(1)} s without moving`,
      `It pushed for ${push.toFixed(1)} s without the wheels turning - it ran into something.`,
      'Check the field map for what is in its way there.', ['amps', 'drive']);
  }
  // At the current limit while still moving - pushing against something it can shove, or asked for too much
  const lim = v('lim'), ul = u('lim');
  if (!out.some((c) => c.id === 'blocked' || c.id === 'push') && lim >= OFF.limS && (!finite(ul) || lim - ul >= 0.25)) {
    add('limit', (lim / OFF.limS) * 0.7, `drive at its current limit for ${lim.toFixed(1)} s`,
      `The drive motors were at their current limit for ${lim.toFixed(1)} s${finite(ul) ? ` (usually ${ul.toFixed(1)} s)` : ''} - pushing as hard as they're allowed to, with nothing left to hold the move on course.  Something pushed back, or the move asked for more than the motors have.`,
      "Look at the field map for what it was shoving.  If nothing, feel the drive for rubbing, or slow that move down.", ['limits', 'amps']);
  }
  // Going into a straight drive pointed differently: the drive holds that heading, so it ends up off to the side
  const ths = theirs.map((q) => (q.steps[i] ? q.steps[i].theta : NaN)).filter(finite);
  if (Array.isArray(m.stop) && m.stop[0] === 'DRIVE' && ths.length >= 2 && finite(step.theta)) {
    const dh = Math.abs(med(ths.map((th) => angDiff(step.theta, th))));
    const next = own.steps[i + 1] || { x: own.end[0], y: own.end[1] };
    const travel = Math.hypot(next.x - step.x, next.y - step.y);
    const side = travel * Math.sin((dh * Math.PI) / 180);
    if (dh >= OFF.headDeg && side >= 1) {
      add('heading', side / 1.5, `started pointed ${dh.toFixed(0)}° off`,
        `It started this step pointed ${dh.toFixed(0)}° differently from usual, and over ${travel.toFixed(0)} in that alone puts it ${side.toFixed(1)} in to the side.`,
        'The heading was already off going in - look at the turn before this step.', ['theta']);
    }
  }
  const batt = v('batt'), ub = u('batt');
  if (finite(ub) && batt <= ub - OFF.battPct) {
    add('batt', 0.9, `battery at ${batt.toFixed(0)}% (usually ${ub.toFixed(0)}%)`,
      `The battery was at ${batt.toFixed(0)}% (usually ${ub.toFixed(0)}%), so the motors were weaker - the robot coasts and settles differently.`,
      'Run autons you care about on a charged battery.', ['battv']);
  }
  const top = v('top'), utop = u('top');
  if (finite(utop) && utop > 50 && Math.abs(top - utop) / utop >= OFF.topFrac) {
    const faster = top > utop, pct = Math.round((Math.abs(top - utop) / utop) * 100);
    add('speed', 0.8, `drove ${pct}% ${faster ? 'faster' : 'slower'}`,
      `It drove ${pct}% ${faster ? 'faster' : 'slower'} than usual (${top.toFixed(0)} rpm at most, usually ${utop.toFixed(0)}) - ${faster ? 'more speed means more overshoot' : 'something held it back: the battery, heat or rubbing'}.`,
      faster ? "Check the move's speed in the code didn't change." : 'Check the battery and motor temperatures, and feel the drive for rubbing.', ['drive']);
  }
  const heat = v('heat');
  if (heat >= 0.1) {
    add('heat', 1.1, `a motor cut its power from heat for ${heat.toFixed(1)} s`,
      `A motor was hot enough to cut its own power for ${heat.toFixed(1)} s in this step, so it was weaker than usual.`,
      'Let the robot cool between runs.  If it heats up fast, something makes it work too hard - feel for rubbing.', ['limits', 'temps']);
  } else if (v('hot') >= LIMITS.hotC) {
    add('hot', 0.9, `drive at ${v('hot').toFixed(0)}°C`, `The drive motors were at ${v('hot').toFixed(0)}°C, so they were cutting their own power.`,
      'Let the drive cool between runs.', ['temps']);
  }
  for (const msg of m.alerts || []) {
    const x = explain(msg), id = x.key.split('|')[0];
    if (['slip', 'weak', 'unplugged', 'imu', 'drivestuck'].includes(id) && !out.some((c) => c.id === id)) {
      add(id, 1.3, x.title.charAt(0).toLowerCase() + x.title.slice(1), `${x.title} in this step.  ${x.why}`, x.fix, x.look);
    }
  }
  return out.sort((a, b) => b.score - a.score);
}

// ---------------------------------------------------------------------------
// Why the claw dropped its pin.  The robot alerts once the claw sensor has read past clawLostMm for 150 ms with the
// claw still closed (telemetry_checks.cpp).  This finds the moment the pin started to leave, looks at what the robot
// was doing just before it, and compares that with the rest of the time this run held a pin without dropping it
// ---------------------------------------------------------------------------

const CLAW = { holdMm: 100 };  // telemetry.hpp's clawHoldMm: under this with the claw closed, it's holding a pin
const DROP = {
  before: 0.4,     // the seconds before the pin left that count as "when it let go"
  shallowMm: 60,   // the pin sat this far from the sensor when the claw closed: not all the way in
};
const DROP_RE = /^claw dropped its pin/;

// What could shake a pin loose, and the least that counts - or 1.25 x the most it did while holding a pin
// otherwise, whichever is more, so a robot that always swings its arm fast doesn't get blamed for it
const DROP_SIGNALS = [
  { id: 'jolt', col: 'jolt', floor: 0.8, unit: ' g', dec: 1,
    text: (v, when) => `A ${v.toFixed(1)} g jolt ${when} - the robot hit something or got hit.`,
    brief: (v) => `hit something (${v.toFixed(1)} g jolt)`, tally: 'right after a hit',
    fix: 'Find what it hit on the field map (the ✕ is where it dropped).  Slow down near that spot, or grip harder so a bump can\'t shake the pin loose.', look: ['jolt', 'claw'] },
  { id: 'turn', col: 'turn', floor: 200, unit: '°/s', dec: 0,
    text: (v, when) => `It was turning at ${v.toFixed(0)}°/s ${when} - a fast turn flings the pin outward.`,
    brief: (v) => `fast turn (${v.toFixed(0)}°/s)`, tally: 'during a fast turn',
    fix: "Turn slower while carrying a pin (lower that move's max speed), or grip harder.", look: ['turn', 'claw'] },
  { id: 'arm', col: 'arm_rpm', floor: 50, unit: ' rpm', dec: 0,
    text: (v, when) => `The arm was swinging (motor at ${v.toFixed(0)} rpm) ${when} - swinging fast throws the pin.`,
    brief: (v) => `arm swinging (${v.toFixed(0)} rpm)`, tally: 'while the arm swung',
    fix: 'Slow the arm down while it carries a pin (lower its max speed), or ease it into the move.', look: ['arm', 'mech', 'claw'] },
  { id: 'armhit', col: 'arm_ma', floor: 1500, unit: ' mA', dec: 0,
    text: (v, when) => `The arm's current jumped to ${v.toFixed(0)} mA ${when} - the arm or the pin hit something.`,
    brief: (v) => `arm hit something (${v.toFixed(0)} mA)`, tally: 'when the arm hit something',
    fix: 'Watch what the arm and pin pass near at that angle - the pin is getting knocked out on the way.', look: ['arm', 'amps', 'claw'] },
  { id: 'lift', col: 'lift_rpm', floor: 50, unit: ' rpm', dec: 0,
    text: (v, when) => `The lift was moving fast (motor at ${v.toFixed(0)} rpm) ${when}.`,
    brief: (v) => `lift moving fast (${v.toFixed(0)} rpm)`, tally: 'while the lift moved fast',
    fix: 'Slow the lift down while it carries a pin, or ease it into the move.', look: ['lift', 'mech', 'claw'] },
  { id: 'tilt', col: 'tilt', floor: 4, unit: '°', dec: 0,
    text: (v, when) => `The robot tipped ${v.toFixed(0)}° ${when} - it drove up onto something, which shakes the claw.`,
    brief: (v) => `tipped ${v.toFixed(0)}°`, tally: 'while the robot was tipped',
    fix: 'Check what is at that spot on the field map.', look: ['tilt', 'claw'] },
];
const DROP_OTHER = {
  shallow: { tally: 'after a shallow grab', fix: 'Drive in a little further before closing, or have autoclose wait until the sensor reads closer.', look: ['claw'] },
  slow: { tally: 'by sliding out slowly', fix: 'The grip is too weak: check the air pressure, the claw pads, and that the claw closes all the way.', look: ['claw'] },
  none: { tally: 'with nothing unusual going on', fix: 'Nothing was moving fast or hitting anything, so check the grip itself: air pressure, worn claw pads, and that the claw closes all the way.', look: ['claw', 'arm'] },
};

// Every stretch the claw was closed with a pin in it: [i0, i1) closed, g the first sample it saw the pin
function clawHolds(run) {
  if (run.holds) return run.holds;
  const c = run.cols, out = [];
  if (c.claw && c.claw_mm) {
    const n = run.t.length;
    for (let i = 0; i < n;) {
      if (c.claw[i] !== 0) { i++; continue; }
      let j = i;
      while (j < n && c.claw[j] === 0) j++;
      let g = i;
      while (g < j && !(c.claw_mm[g] < CLAW.holdMm)) g++;
      if (g < j) out.push({ i0: i, i1: j, g });
      i = j;
    }
  }
  run.holds = out;
  return out;
}

// What holding a pin normally looks like in this run, leaving out the drops: the 95th percentile of each signal,
// and how far from the sensor the pin usually sits right after a grab
function holdBaseline(run) {
  if (run.holdBase) return run.holdBase;
  const c = run.cols, t = run.t;
  const drops = run.events.filter((e) => e.type === 'ALERT' && DROP_RE.test(e.msg)).map((e) => e.t);
  const near = (x) => drops.some((d) => x > d - 1.5 && x < d + 0.5);
  const idx = [];
  const grabs = [];
  for (const hd of clawHolds(run)) {
    for (let j = hd.g; j < hd.i1; j++) if (c.claw_mm[j] < CLAW.holdMm && !near(t[j])) idx.push(j);
    if (!drops.some((d) => d >= t[hd.g] && d <= t[hd.i1 - 1] + 0.5)) grabs.push(med(Array.from(c.claw_mm.subarray(hd.g, Math.min(hd.g + 6, hd.i1)))));
  }
  const base = { grab: med(grabs) };
  for (const s of DROP_SIGNALS) {
    const v = c[s.col] && idx.length >= 20 ? idx.map((j) => Math.abs(c[s.col][j])).filter(finite).sort((p, q) => p - q) : [];
    base[s.id] = v.length ? v[Math.floor(v.length * 0.95)] : NaN;
  }
  run.holdBase = base;
  return base;
}

function diagnoseDrop(run, tAlert) {
  const c = run.cols, t = run.t;
  if (!c.claw || !c.claw_mm || !t.length) return null;
  // Back from the alert to the last reading that still saw the pin
  let iHeld = clamp(lowerBound(t, tAlert) - 1, 0, t.length - 1);  // the last row before the alert
  while (iHeld > 0 && !(c.claw_mm[iHeld] < CLAW.holdMm) && c.claw[iHeld - 1] === 0) iHeld--;
  const iLeave = Math.min(iHeld + 1, t.length - 1);
  const tLeave = t[iLeave];
  const hold = clawHolds(run).find((hd) => hd.i0 <= iHeld && iHeld < hd.i1);
  const iGrab = hold ? hold.g : iHeld;
  const base = holdBaseline(run);
  const typical = med(Array.from(c.claw_mm.subarray(iGrab, Math.max(iGrab + 1, lowerBound(t, tLeave - 0.6)))));
  const grabMm = med(Array.from(c.claw_mm.subarray(iGrab, Math.min(iGrab + 6, iHeld + 1))));

  // The reading came back with the claw still closed: the pin never left, the sensor flickered
  let back = null;
  for (let j = lowerBound(t, tAlert); j < t.length && t[j] <= tAlert + 1.5; j++) {
    if (c.claw[j] !== 0) break;
    if (c.claw_mm[j] < CLAW.holdMm) { back = t[j] - tLeave; break; }
  }

  // Crept out over a while, or gone all at once
  let k = iHeld;
  while (k > iGrab && c.claw_mm[k - 1] > typical + 10 && c.claw_mm[k - 1] <= c.claw_mm[k] + 5) k--;
  const creepS = t[iHeld] - t[k], creepMm = c.claw_mm[iHeld] - typical;
  const slow = creepMm >= 25 && creepS >= 0.15;

  const causes = [];
  const [w0, w1] = sampleRange(run, tLeave - DROP.before, tLeave + 0.05);
  for (const s of DROP_SIGNALS) {
    const col = c[s.col];
    if (!col) continue;
    let v = -Infinity, at = -1;
    for (let j = w0; j < w1; j++) if (Math.abs(col[j]) > v) { v = Math.abs(col[j]); at = j; }
    if (at < 0) continue;
    const thr = Math.max(s.floor, finite(base[s.id]) ? 1.25 * base[s.id] : 0);
    if (v < thr) continue;
    const dt = tLeave - t[at];
    const when = dt < 0.08 ? 'just as the pin came out' : `${dt.toFixed(1)} s before the pin came out`;
    const usual = finite(base[s.id]) ? `  Holding a pin the rest of this run, it never went past ${base[s.id].toFixed(s.dec)}${s.unit}.` : '';
    causes.push({ id: s.id, score: v / thr, brief: s.brief(v), text: s.text(v, when) + usual, fix: s.fix, look: s.look, tally: s.tally });
  }
  if (finite(grabMm) && grabMm >= DROP.shallowMm && (!finite(base.grab) || grabMm >= base.grab + 20)) {
    causes.push({ id: 'shallow', score: grabMm / DROP.shallowMm, brief: `shallow grab (${grabMm.toFixed(0)} mm)`, ...DROP_OTHER.shallow,
      text: `When the claw closed, the pin sat ${grabMm.toFixed(0)} mm from the sensor${finite(base.grab) ? ` - it usually sits at ${base.grab.toFixed(0)} mm` : ''}.  It wasn't all the way in, so it didn't take much to lose it.` });
  }
  if (slow) {
    causes.push({ id: 'slow', score: 1.1, brief: 'slid out slowly', ...DROP_OTHER.slow,
      text: `It slid out slowly: the sensor reading crept from ${typical.toFixed(0)} to ${c.claw_mm[iHeld].toFixed(0)} mm over ${creepS.toFixed(1)} s before the pin came out, so the claw wasn't gripping hard enough to hold it.` });
  }
  causes.sort((p, q) => q.score - p.score);

  const ctx = [`It had held the pin for ${(t[iHeld] - t[iGrab]).toFixed(1)} s`];
  if (run.step[iLeave]) ctx.push(`during “${run.step[iLeave]}”`);
  if (run.lstate[iLeave]) ctx.push(`with the lift at ${run.lstate[iLeave]}`);
  const spd = c.speed ? c.speed[iLeave] : NaN;
  if (finite(spd)) ctx.push(spd > 5 ? `driving ${spd.toFixed(0)} in/s` : 'not driving');
  return {
    t: tLeave, tAlert, glitch: back, slow, causes, heldS: t[iHeld] - t[iGrab], step: run.step[iLeave] || '', ctx: `${ctx.join(', ')}.${slow ? '' : '  The pin came out all at once.'}`,
    top: causes[0] || { id: 'none', brief: 'nothing unusual', ...DROP_OTHER.none,
      text: `Nothing was moving fast or hitting anything when it let go.${c.jolt ? '' : "  (This log is from before the robot logged jolts, so a hit wouldn't show.)"}` },
  };
}

// A move that stopped far from its target, with what the robot measured in that step.  When the step also ended
// somewhere unusual, the "ended … from where it usually ends" finding already says all this - so it's left out here
function explainStop(p, rep, f) {
  if (!rep.own) return f;
  const drift = rep.findings.find((x) => x.key === 'drift');
  const stepOf = (t) => p.steps.filter((s) => s.t < t).length - 1;
  const times = f.times.filter((tm) => !drift || stepOf(tm.t) !== drift.step);
  if (!times.length) return null;
  const k = stepOf(times[0].t);
  const cs = times.length === 1 && k >= 0 ? offCauses(k, rep.own, rep.same).filter((c) => c.id !== 'short') : [];
  if (!cs.length) return { ...f, times };
  return {
    ...f, times, lead: 'Likely why', fix: cs[0].fix, look: [...new Set([...f.look, ...cs.flatMap((c) => c.look)])],
    why: `${cs[0].text}${cs[1] ? `  Also: ${joinList(cs.slice(1, 3).map((c) => c.brief))}.` : ''}`,
  };
}

// A far-off stop with where each of those moves was sent, and which way it missed
function stopMisses(p, f) {
  if (!f) return f;
  const mvs = f.times.map((tm) => (p.moves || []).filter((mv) => mv.stopped && mv.t <= tm.t && mv.t1 >= tm.t - 0.05).pop()).filter(Boolean);
  if (!mvs.length) return f;
  const said = `${mvs.length === 1 ? 'It' : 'The first'} was a ${moveText(mvs[0])}.`;
  return { ...f, why: f.lead ? `${f.why}  ${said}` : `${said}  ${f.why}` };
}

// The claw-drop finding, rewritten around what each drop's diagnosis found
function explainDrops(run, f) {
  const ds = f.times.map((tm) => ({ tm, d: diagnoseDrop(run, tm.t) })).filter((x) => x.d);
  if (!ds.length) return f;
  const real = ds.filter((x) => x.d.glitch === null), flicker = ds.filter((x) => x.d.glitch !== null);
  const at = (x) => ({ ...x.tm, t: x.d.t - 1.2, t1: x.d.tAlert + 0.6, at: x.d.t });
  if (!real.length) {
    return { ...f, sev: 'warn', title: 'The claw sensor lost sight of the pin',
      why: `It read the pin again ${flicker[0].d.glitch.toFixed(1)} s later without the claw opening, so the pin most likely never left - the sensor flickered, or the pin rattled in the claw.`,
      fix: "Check the claw sensor's cable, and that it points straight at where the pin sits.", look: ['claw'], times: flicker.map(at) };
  }
  const flickNote = flicker.length ? `  ${plural(flicker.length, 'other alert')} ${flicker.length === 1 ? 'was' : 'were'} probably the sensor flickering - it saw the pin again right after.` : '';
  const looks = new Set(['claw', ...real.flatMap((x) => x.d.top.look)]);
  if (real.length === 1) {
    const d = real[0].d;
    const also = d.causes[1] ? `  Also: ${d.causes[1].text}` : '';
    return { ...f, lead: d.causes.length ? 'Likely why' : null, why: `${d.top.text}${also}  ${d.ctx}${flickNote}`, fix: d.top.fix, look: [...looks], times: real.map(at), more: () => dropHistory(run.name) };
  }
  const counts = new Map();
  for (const x of real) counts.set(x.d.top.id, (counts.get(x.d.top.id) || []).concat(x));
  const groups = [...counts.values()].sort((p, q) => q.length - p.length);
  const tally = groups.map((g, k) => `${k === 0 ? `${g.length} of the ${real.length} drops` : g.length} happened ${g[0].d.top.tally}`);
  return {
    ...f, lead: groups[0][0].d.top.id !== 'none' ? 'Likely why' : null,
    why: `${tally.join('; ')}.${flickNote}`, fix: groups[0][0].d.top.fix, look: [...looks],
    times: real.map(at), more: () => dropHistory(run.name), details: real.map((x) => ({ ...at(x), text: `${x.d.top.brief} · held it ${x.d.heldS.toFixed(1)} s${x.d.step ? `, during “${x.d.step}”` : ''}` })),
  };
}

// The same diagnosis over the newest other runs with drops - is it the same cause every time?
async function dropHistory(runName) {
  const others = (S.list ? S.list.runs : []).filter((r) => r.name !== runName && r.parts.some((q) => (q.alertMsgs || []).some((m) => DROP_RE.test(m)))).slice(0, 8);
  if (!others.length) return null;
  const runs = (await Promise.all(others.map((r) => getRun(r.name).catch(() => null)))).filter(Boolean);
  const counts = new Map();
  let n = 0;
  for (const run of runs) {
    for (const e of run.events) {
      if (e.type !== 'ALERT' || !DROP_RE.test(e.msg)) continue;
      const d = diagnoseDrop(run, e.t);
      if (!d || d.glitch !== null) continue;
      n++;
      counts.set(d.top.tally, (counts.get(d.top.tally) || 0) + 1);
    }
  }
  if (!n) return null;
  const tally = [...counts.entries()].sort((p, q) => q[1] - p[1]);
  const how = tally.length === 1 ? `, ${n === 1 ? '' : 'all '}${tally[0][0]}` : `: ${joinList(tally.map(([what, k]) => `${k} ${what}`))}`;
  return `In ${plural(runs.length, 'other run')} it dropped ${plural(n, 'pin')}${how}.`;
}

// Alerts grouped into findings - the same problem (on the same motor) is one finding, with every time it happened
function groupAlerts(alerts) {
  const by = new Map();
  for (const a of alerts) {
    const x = explain(a.msg);
    let f = by.get(x.key);
    if (!f) by.set(x.key, (f = { ...x, times: [] }));
    f.times.push({ t: a.t, msg: a.msg, part: a.part });
  }
  return [...by.values()];
}

// Everything to check in one part of a loaded run, with times in run seconds
function partFindings(run, p, rep) {
  const out = groupAlerts(p.alerts.map((e) => ({ t: e.t, msg: e.msg, part: p.i })))
    .map((f) => (f.key.startsWith('clawdrop|') ? explainDrops(run, f) : f.key.startsWith('faroff|') ? stopMisses(p, rep ? explainStop(p, rep, f) : f) : f))
    .filter(Boolean);
  if (rep) {
    for (const f of rep.findings) {
      out.push({ ...f, times: f.times.map((tm) => ({ t: p.t0 + tm.t, t1: tm.t1 === undefined ? undefined : p.t0 + tm.t1, part: p.i })) });
    }
  }
  return out;
}

const SEV_ORDER = { bad: 0, warn: 1 };
function sortFindings(list) {
  return list.slice().sort((a, b) => SEV_ORDER[a.sev] - SEV_ORDER[b.sev] || ((a.times[0] || {}).t ?? 1e9) - ((b.times[0] || {}).t ?? 1e9));
}

// How many things to check in a run, for the run list - from the summary alone, no log loading
function runStatus(r) {
  if (r.status) return r.status;
  let n = 0, bad = false;
  r.parts.forEach((q, i) => {
    const sig = partSig(q);
    const rep = sig ? autonReport(shortFromSummary(q), autonHistory(r.name, i, sig)) : null;
    // A far-off stop in the step the drift finding is about is left out on the page (explainStop) - here too
    const drift = rep && rep.findings.find((f) => f.key === 'drift');
    const covered = new Set((drift && q.steps[drift.step] && q.steps[drift.step][5] && q.steps[drift.step][5].alerts) || []);
    if (Array.isArray(q.alertMsgs)) {
      const msgs = q.alertMsgs.filter((msg) => !(covered.has(msg) && explain(msg).key.startsWith('faroff|')));
      for (const f of groupAlerts(msgs.map((msg) => ({ msg })))) { n++; bad = bad || f.sev === 'bad'; }
    } else n += q.alerts;
    if (rep) for (const f of rep.findings) { n++; bad = bad || f.sev === 'bad'; }
  });
  r.status = { n, bad };
  return r.status;
}

function statusBadge(st, big = false) {
  if (!st.n) return h('span', { class: `badge good${big ? ' big' : ''}`, title: 'Nothing to check' }, '✓');
  return h('span', { class: `badge ${st.bad ? 'bad' : 'warn'}${big ? ' big' : ''}`, title: `${plural(st.n, 'thing')} to check` },
    st.bad ? '!! ' : '▲ ', String(st.n));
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
  for (const r of S.list.runs) {
    if (q && !runLabel(r.name).toLowerCase().includes(q) && !r.note.toLowerCase().includes(q)) continue;
    el.append(runItem(r));
  }
}

function runSummaryLine(r) {
  const autons = r.parts.filter((p) => p.mode === 'A' && p.t1 - p.t0 > 0.5);
  const driver = r.parts.filter((p) => p.mode === 'D').reduce((s, p) => s + p.t1 - p.t0, 0);
  const scores = r.parts.reduce((s, p) => s + p.scores, 0);
  return [
    autons.length === 1 ? `${autons[0].name || 'auton'} ${fmtDur(autons[0].t1 - autons[0].t0)}` : autons.length ? plural(autons.length, 'auton') : null,
    driver >= 5 ? `${fmtDur(driver)} driving` : null,
    scores ? plural(scores, 'score') : null,
  ].filter(Boolean).join(' · ') || 'nothing ran';
}

function runItem(r) {
  return h('button', {
    type: 'button',
    class: `run-item${S.view === 'run' && r.name === S.run ? ' on' : ''}${S.fresh.has(r.name) ? ' new' : ''}`,
    onclick: () => showRun(r.name),
  },
  h('div', { class: 'run-top' }, h('span', { class: 'run-name' }, runLabel(r.name)), h('span', { class: 'run-when' }, fmtWhen(r.mtime)), statusBadge(runStatus(r))),
  h('div', { class: 'run-sum' }, runSummaryLine(r)),
  r.where === 'card' ? h('div', { class: 'run-sum' }, 'on the card only') : null,
  r.note ? h('div', { class: 'run-note' }, r.note) : null);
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
  closeMoment();
  if (S.group) S.group.destroy();
  for (const f of S.fields) f.destroy();
  S.group = null;
  S.fields = [];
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
  if (S.view === 'compare') showCompare();
  else if (S.run) showRun(S.run, S.part);
}

function toolbarSpikes(onChange) {
  return h('span', { class: 'tb-group' },
    h('label', { title: 'Rings the moments a line jumps away and straight back - a bump, a hit, a glitch' },
      h('input', { type: 'checkbox', checked: S.spikes.on, onchange: (e) => { S.spikes.on = e.target.checked; store.set('spikes', S.spikes); onChange(); } }),
      'Mark spikes'),
    h('select', {
      'aria-label': 'How many spikes to mark', disabled: !S.spikes.on,
      onchange: (e) => { S.spikes.level = e.target.value; store.set('spikes', S.spikes); onChange(); },
    }, [['low', 'Only big ones'], ['med', 'Normal'], ['high', 'More']].map(([v, t]) => h('option', { value: v, selected: S.spikes.level === v }, t))));
}

const HINT = 'Click a chart for every graph at that moment · drag across to zoom in · double-click or Esc to zoom out';

// A folded section.  build(body) runs the first time it opens
function foldout(title, sub, build) {
  const body = h('div', { class: 'fold-body' });
  const el = h('details', { class: 'fold' }, h('summary', {}, h('span', { class: 'fold-title' }, title), sub ? h('span', { class: 'fold-sub' }, sub) : null), body);
  let built = false;
  const ensure = () => { if (!built) { built = true; build(body); } };
  el.addEventListener('toggle', () => { if (el.open) ensure(); });
  return { el, body, ensure, isBuilt: () => built };
}

// ---------------------------------------------------------------------------
// Run view
// ---------------------------------------------------------------------------

async function showRun(name, part = null) {
  S.view = 'run';
  S.run = name;
  S.part = part;
  document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('on', b.dataset.view === 'run'));
  setHash();
  renderSidebar();
  const token = ++S.token;
  clearMain().append(h('div', { class: 'loading' }, `Loading ${runLabel(name)}…`));
  let run, stratMap = {};
  try {
    [run, stratMap] = await Promise.all([getRun(name), getStrat(name)]);
  } catch (e) {
    if (token === S.token) clearMain().append(h('div', { class: 'empty-state' }, h('h2', {}, e.message)));
    return;
  }
  if (token !== S.token) return;
  S.fresh.delete(name);
  if (part !== null && !run.parts[part]) { part = S.part = null; setHash(true); }
  const main = clearMain();
  const info = (S.list && S.list.runs.find((r) => r.name === name)) || { note: '', mtime: 0 };

  // Every auton part checked against its other runs, and what to look at in each part
  const reports = new Map();
  for (const p of run.parts) {
    if (p.mode === 'A' && p.steps.length) reports.set(p.i, autonReport(shortFromRun(run, p), autonHistory(name, p.i, stepSig(p.steps.map((s) => s.name)))));
  }
  const findingsOf = new Map(run.parts.map((p) => [p.i, partFindings(run, p, reports.get(p.i))]));
  const P = part === null ? null : run.parts[part];
  const a = P ? P.t0 : run.t0, b = P ? P.t1 : run.t1;
  const rep = P ? reports.get(P.i) || null : null;
  const findings = sortFindings(P ? findingsOf.get(P.i) : run.parts.flatMap((p) => findingsOf.get(p.i).map((f) => ({ ...f, where: p.label }))));

  main.append(runHead(run, info), partTabs(run, findingsOf));
  const left = h('div', { class: 'col' });
  const side = h('aside', { class: 'side' });
  main.append(h('div', { class: 'split' }, left, side));

  // Every time on the page something was flagged, for the "Everything at this moment" view to step through
  const issues = findings.flatMap((f) => f.times.map((tm) => ({ t: instantOf(tm), f, tm }))).sort((x, y) => x.t - y.t);
  const moment = (tm, f) => {
    const k = issues.findIndex((x) => x.f === f && Math.abs(x.t - instantOf(tm)) < 1e-6);
    openMoment(run, instantOf(tm), { issues, k, span: spanFor(tm), reports, stratMap });
  };
  const view = runField(run, P, a, b, rep, side);
  const closer = runCloser(run, P, a, b, view, (x) => openMoment(run, x, { issues, reports, stratMap }));
  const st = rangeStats(run, a, b);
  left.append(findingsCard(run, findings, okLines(run, P ? [P] : run.parts, P ? (rep ? [rep] : []) : [...reports.values()], st), closer.focus, moment));
  left.append(tiles(run, P, a, b, rep, st));
  const stratParts = P ? (stratMap && stratMap[String(P.i)] ? [[P, stratMap[String(P.i)]]] : [])
    : run.parts.filter((p) => p.mode === 'A' && stratMap && stratMap[String(p.i)]).map((p) => [p, stratMap[String(p.i)]]);
  for (const [sp, sr] of stratParts) {
    left.append(stratDiagnosisPanel(run, sp, sr, !P, closer.focus, view, (t0, t1) => openMoment(run, t0, {
      issues, span: Math.max(1.5, Math.min(6, (t1 - t0) / 2 + 1)), reports, stratMap,
    })));
  }
  if (rep) left.append(stepsPanel(run, P, rep, closer.focus, view));
  if (!P) left.append(partsPanel(run, findingsOf));
  left.append(closer.el, eventsFold(run, a, b, closer.focus).el);
}

function runHead(run, info) {
  const note = h('textarea', { class: 'note', 'aria-label': 'Notes for this run', placeholder: 'Notes - what you were testing, what went wrong.  Saved on this laptop.' });
  note.value = info.note || '';
  let timer = null;
  note.addEventListener('input', () => { clearTimeout(timer); timer = setTimeout(() => saveNote(run.name, note.value), 500); });
  const start = run.events.find((e) => e.msg.startsWith('program start'));
  const batt = start && /battery (\d+)%/.exec(start.msg);
  return h('div', { class: 'head' },
    h('div', { class: 'titles' },
      h('h1', {}, runLabel(run.name)),
      h('div', { class: 'meta' }, [fmtWhen(info.mtime), `${fmtDur(run.t1 - run.t0)} long`, batt && `started on ${batt[1]}% battery`,
        run.build && `code built ${fmtBuild(run.build)}`].filter(Boolean).join(' · '))),
    note);
}

function partTabs(run, findingsOf) {
  const status = (list) => ({ n: list.length, bad: list.some((f) => f.sev === 'bad') });
  const all = run.parts.flatMap((p) => findingsOf.get(p.i));
  const tab = (i, label, sub, mode, st) => h('button', {
    type: 'button', role: 'tab', 'aria-selected': String(S.part === i),
    class: `ptab${mode ? ` ${mode}` : ''}${S.part === i ? ' on' : ''}`,
    onclick: () => { if (S.part !== i) showRun(run.name, i); },
  }, h('span', { class: 'ptab-name' }, label), h('span', { class: 'ptab-sub' }, sub), statusBadge(st));
  return h('div', { class: 'part-tabs', role: 'tablist', 'aria-label': 'Which part of the run' },
    tab(null, 'Whole run', fmtDur(run.t1 - run.t0), null, status(all)),
    run.parts.filter((p) => (p.mode !== 'X' && p.dur > 0.5) || p.alerts.length)
      .map((p) => tab(p.i, p.label, p.name ? `${p.name} · ${fmtDur(p.dur)}` : fmtDur(p.dur), p.mode, status(findingsOf.get(p.i)))));
}

// The field on the side: the path, steps, problems and scores, and the robot at the chart cursor or hovered step
function runField(run, P, a, b, rep, host) {
  const panelEl = h('section', { class: 'panel' }, h('h3', {}, 'Where it went'));
  const field = new FieldMap(panelEl);
  S.fields.push(field);
  const readoutEl = h('div', { class: 'readout' });
  panelEl.append(fieldKey(!!(rep && rep.n), run.parts.some((p) => p.moves && p.moves.some((mv) => finite(mv.tx)))), readoutEl);
  host.append(panelEl);

  const [i0, i1] = sampleRange(run, a, b);
  const has = !!run.cols.x && i1 > i0;
  const xs = run.cols.x, ys = run.cols.y;
  let zoom = null;
  const rest = P
    ? `The box is where the robot was at the end of ${P.label}.  Hover ${rep ? 'a step or ' : ''}a chart to move it.`
    : 'The box is where the robot ended.  Blue is auton, grey is driving.';

  const draw = (hl) => {
    const paths = [];
    if (has) {
      for (const p of run.parts) {
        const s0 = Math.max(p.s0, i0), s1 = Math.min(p.s1, i1);
        if (s1 - s0 < 2) continue;
        const auton = p.mode === 'A';
        paths.push({ xs, ys, i0: s0, i1: s1, color: auton ? THEME.auton : THEME.driver, width: auton ? 2.5 : 1.5, alpha: hl ? 0.3 : 1 });
      }
      if (hl) {
        const [h0, h1] = sampleRange(run, hl[0], hl[1]);
        const p = partAt(run, (hl[0] + hl[1]) / 2);
        paths.push({ xs, ys, i0: Math.max(h0, i0), i1: Math.min(h1, i1), color: p && p.mode !== 'A' ? THEME.text2 : THEME.auton, width: 4 });
      }
    }
    const points = [];
    if (rep) for (const r of rep.rows) if (finite(r.sx)) points.push({ x: r.sx, y: r.sy, kind: 'ghost' });
    // Where each auton move was sent: a dashed line from where it started to a + on its target.  Hovering a step
    // brings out its own moves
    const aims = [];
    for (const p of run.parts) {
      for (const mv of p.moves || []) {
        if (mv.t < a || mv.t > b || !finite(mv.tx)) continue;
        const lit = hl && mv.t <= hl[1] && mv.t1 >= hl[0];
        aims.push({ fx: mv.fx, fy: mv.fy, tx: mv.tx, ty: mv.ty, alpha: hl ? (lit ? 1 : 0.15) : 0.6 });
      }
    }
    for (const e of run.events) {
      if (e.t < a || e.t > b) continue;
      if (e.type === 'STEP') points.push({ x: e.x, y: e.y, kind: 'step', label: (/^step (\d+)/.exec(e.msg) || [])[1], color: THEME.auton });
      else if (e.type === 'ALERT' && !e.msg.startsWith('missing at start')) points.push({ x: e.x, y: e.y, kind: 'alert' });
      else if (e.type === 'SCORE') points.push({ x: e.x, y: e.y, kind: 'score' });
    }
    field.set({ paths, points, aims });
  };
  const robotAt = (t) => {
    if (!has) return -1;
    const i = clamp(nearestIndex(run.t, t === null ? b : t), i0, i1 - 1);
    field.set({ robots: [{ x: xs[i], y: ys[i], theta: run.cols.theta ? run.cols.theta[i] : 0, color: THEME.text }] });
    return i;
  };
  const say = (html) => { readoutEl.innerHTML = has ? html : 'This log has no position, so there is no path to draw.'; };

  if (has) field.set({ view: fitView(xs, ys, i0, i1) });
  draw(null);
  robotAt(null);
  say(rest);
  return {
    cursor(x) {
      if (x === null) { robotAt(null); say(rest); return; }
      say(readout(run, x, robotAt(x)));
    },
    zoom(range) { zoom = range; draw(zoom); },
    step(r, t0, t1) {
      draw([t0, t1]);
      robotAt(t1);
      const mv = P && (P.moves || []).filter((m) => m.t >= t0 - 1e-6 && m.t < t1 && (finite(m.tx) || finite(m.th))).pop();
      say(`<b>${esc(stepRef(r.n, r.name))}</b> is the bright line; the box is where it ended.${rep && rep.n ? '  Hollow rings are where each step usually starts.' : ''}${mv ? `<br>Its last move: ${esc(moveText(mv))}.` : ''}`);
    },
    unstep() { draw(zoom); robotAt(null); say(rest); },
  };
}

// The square of the field worth showing: everywhere the robot went, plus a margin - at least two tiles across
function fitView(xs, ys, i0 = 0, i1 = xs.length) {
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (let i = i0; i < i1; i++) {
    if (!finite(xs[i]) || !finite(ys[i])) continue;
    x0 = Math.min(x0, xs[i]); x1 = Math.max(x1, xs[i]); y0 = Math.min(y0, ys[i]); y1 = Math.max(y1, ys[i]);
  }
  if (!finite(x0)) return null;
  const span = Math.max(48, x1 - x0 + 24, y1 - y0 + 24);
  if (span >= 120) return null;
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  return [clamp(cx - span / 2, -72, 72 - span), clamp(cy - span / 2, -72, 72 - span), span];
}

function fieldKey(ghost, aims) {
  return h('div', { class: 'field-key' },
    h('span', {}, h('i', { class: 'k-line auton' }), 'auton'),
    h('span', {}, h('i', { class: 'k-line driver' }), 'driving'),
    aims ? h('span', {}, h('i', { class: 'k-line aim' }), h('i', { class: 'k-aim' }, '+'), 'where a move was sent') : null,
    h('span', {}, h('i', { class: 'k-dot' }), 'step starts'),
    ghost ? h('span', {}, h('i', { class: 'k-ghost' }), 'usual step start') : null,
    h('span', {}, h('i', { class: 'k-x' }, '✕'), 'problem'),
    h('span', {}, h('i', { class: 'k-dia' }), 'score'));
}

function readout(run, x, i) {
  const p = partAt(run, x);
  const c = run.cols;
  const bits = [];
  if (c.x && i >= 0) bits.push(`at (${fmtNum(c.x[i], 1)}, ${fmtNum(c.y[i], 1)}) facing ${fmtHeading(c.theta ? c.theta[i] : NaN)}`);
  if (i >= 0 && run.lstate[i]) bits.push(`lift ${esc(run.lstate[i])}${run.side[i] ? ` ${esc(run.side[i])}` : ''}`);
  if (i >= 0 && run.step[i]) bits.push(`doing “${esc(run.step[i])}”`);
  return `<b>${p ? `${p.label}, ${fmtTime(x - p.t0)} in` : fmtTime(x)}</b><br>${bits.join(' · ')}`;
}

function rangeStats(run, a, b) {
  const [i0, i1] = sampleRange(run, a, b);
  const c = run.cols;
  const col = (k) => (c[k] ? Array.from(c[k].subarray(i0, i1)).filter(finite) : []);
  const max = (v) => (v.length ? Math.max(...v) : NaN);
  const min = (v) => (v.length ? Math.min(...v) : NaN);
  const batt = col('batt');
  // the longest stretch under the robot's sag limit - a dip for one sample is normal
  let sagS = 0;
  if (c.batt_mv) {
    let from = null;
    for (let i = i0; i < i1; i++) {
      const low = c.batt_mv[i] < LIMITS.sagV * 1000;
      if (low && from === null) from = run.t[i];
      if (from !== null && (!low || i === i1 - 1)) { sagS = Math.max(sagS, run.t[i] - from); from = low ? from : null; }
    }
  }
  const temps = [['drive', max(col('t_drive'))], ['lift', max(col('t_lift'))], ['arm', max(col('t_arm'))]].filter(([, v]) => finite(v));
  return {
    batt: batt.length ? [batt[0], batt[batt.length - 1]] : null,
    lowV: min(col('batt_mv')) / 1000,
    sagS,
    hottest: temps.length ? temps.reduce((m, x) => (x[1] > m[1] ? x : m)) : null,
  };
}

// What was checked and came out fine - shown when there's nothing to fix, so "nothing" means something
function okLines(run, parts, reps, st) {
  const out = [];
  if (!parts.some((p) => p.alerts.length)) out.push("The robot didn't report any problems.");
  const checked = reps.filter((r) => r.n >= 2);
  if (checked.length && checked.every((r) => !r.findings.length)) {
    out.push(checked.length === 1 ? `Every step took about as long, and ended about where it usually does, as in the last ${checked[0].n} runs of this auton.`
      : 'Every auton ran like its earlier runs.');
  } else if (reps.some((r) => r.n < 2)) out.push('Run this auton a couple more times and it will also be checked against those runs.');
  const battOk = !st.batt || (st.batt[0] >= LIMITS.battLowPct && st.sagS < 0.3);
  if (battOk && !(st.hottest && st.hottest[1] >= LIMITS.hotC)) out.push('Battery and motor temperatures were fine.');
  return out;
}

function findingsCard(run, list, ok, focus, moment) {
  const el = h('section', { class: 'panel findings' });
  if (!list.length) {
    el.append(h('div', { class: 'verdict good' }, sevIcon('good'), h('span', {}, 'Nothing to fix')),
      h('ul', { class: 'ok-list' }, ok.map((l) => h('li', {}, l))));
    return el;
  }
  const bad = list.some((f) => f.sev === 'bad');
  el.append(h('div', { class: `verdict ${bad ? 'bad' : 'warn'}` }, sevIcon(bad ? 'bad' : 'warn'), h('span', {}, `${plural(list.length, 'thing')} to check`)),
    h('p', { class: 'verdict-sub' }, 'Worst first.  Each one says what happened, why it matters and what to try.  “Show me” opens the charts at that moment; “All graphs” shows every chart and reading at once, and can ask AI.'));
  el.append(h('ol', { class: 'finding-list' }, list.map((f) => findingItem(run, f, focus, moment))));
  if (ok.length) el.append(h('p', { class: 'ok-line' }, sevIcon('good'), ok.join('  ')));
  return el;
}

function findingItem(run, f, focus, moment) {
  const when = (tm) => {  // the moment itself (at), not the start of the stretch the charts open on
    const t = tm.at === undefined ? tm.t : tm.at, p = run.parts[tm.part];
    return p ? `${fmtTime(t - p.t0)} in` : fmtTime(t);
  };
  const times = f.details ? [] : f.times.slice(0, 6);
  const go = (tm) => () => focus(tm.t, tm.t1, f.look, tm.at === undefined ? tm.t : tm.at);
  let more = null;
  if (f.more) {
    more = h('p', { class: 'f-more muted' }, 'Checking your other runs…');
    f.more().then((text) => { if (text) more.textContent = text; else more.remove(); }, () => more.remove());
  }
  return h('li', { class: `finding ${f.sev}` },
    h('div', { class: 'f-title' }, sevIcon(f.sev), h('span', { class: 'f-text' }, f.title),
      f.times.length > 1 ? h('span', { class: 'f-count' }, `${f.times.length} times`) : null,
      f.where ? h('span', { class: 'f-where' }, f.where) : null),
    f.why ? h('p', { class: 'f-why' }, f.lead ? h('b', { class: 'f-lead' }, `${f.lead}: `) : null, f.why) : null,
    f.details ? h('ul', { class: 'f-details' }, f.details.map((d) => h('li', {},
      h('button', { type: 'button', class: 'when', title: 'Open the charts at this moment', onclick: go(d) }, when(d)),
      moment ? h('button', { type: 'button', class: 'when all', title: 'Every chart and reading at this moment, and Ask AI', onclick: () => moment(d, f) }, 'All graphs') : null,
      h('span', {}, d.text)))) : null,
    more,
    f.fix ? h('p', { class: 'f-fix' }, h('b', {}, 'Try: '), f.fix) : null,
    times.length ? h('div', { class: 'f-when' },
      times.map((tm, k) => h('button', {
        type: 'button', class: 'when', title: tm.msg ? `The robot wrote: ${tm.msg}` : 'Open the charts at this moment',
        onclick: go(tm),
      }, k === 0 ? `Show me · ${when(tm)}` : when(tm))),
      moment ? h('button', {
        type: 'button', class: 'when all', title: 'Every chart and reading at this moment, and Ask AI', onclick: () => moment(times[0], f),
      }, 'All graphs at this moment') : null,
      f.times.length > times.length ? h('span', { class: 'muted' }, `and ${f.times.length - times.length} more`) : null) : null);
}

function tile(label, value, sub, status) {
  return h('div', { class: 'tile' },
    h('div', { class: 'tile-label' }, label),
    h('div', { class: 'tile-value' }, value),
    sub ? h('div', { class: 'tile-sub' }, sub) : null,
    status ? h('div', { class: `tile-status ${status[0]}` }, sevIcon(status[0]), status[1]) : null);
}

function tiles(run, P, a, b, rep, st) {
  const out = [];
  if (st.batt) {
    const status = st.batt[0] < LIMITS.battLowPct ? ['warn', `started under ${LIMITS.battLowPct}%`]
      : st.sagS >= 0.3 ? ['warn', `under ${LIMITS.sagV} V for ${st.sagS.toFixed(1)} s`] : ['good', 'fine'];
    out.push(tile('Battery', `${st.batt[0].toFixed(0)}% → ${st.batt[1].toFixed(0)}%`,
      finite(st.lowV) ? `lowest ${st.lowV.toFixed(1)} V${st.lowV < LIMITS.sagV && st.sagS < 0.3 ? ', only for a moment' : ''}` : '', status));
  }
  if (st.hottest) {
    const [name, v] = st.hottest;
    out.push(tile('Hottest motor', `${v.toFixed(0)}°C`, `a ${name} motor`,
      v >= LIMITS.hotC ? ['warn', 'hot - losing power'] : ['good', v >= LIMITS.hotC - 10 ? 'warm, still fine' : 'cool']));
  }
  const scores = run.events.filter((e) => e.type === 'SCORE' && e.t >= a && e.t <= b);
  const cycles = scores.map((e) => /cycle ([\d.]+) s/.exec(e.msg)).filter(Boolean).map((m) => +m[1]);
  out.push(tile('Scores', String(scores.length),
    rep && rep.n ? `usually ${rep.usualScores}` : cycles.length ? `every ${(cycles.reduce((s, v) => s + v, 0) / cycles.length).toFixed(1)} s on average, best ${Math.min(...cycles).toFixed(1)} s` : '',
    rep && rep.n >= 2 && scores.length < rep.usualScores ? ['bad', 'fewer than usual'] : null));
  out.push(tile(P ? 'Length' : 'Whole run', fmtDur(b - a), rep && rep.n ? `usually ${fmtDur(rep.usualDur)}` : P ? '' : runSummaryLine((S.list && S.list.runs.find((r) => r.name === run.name)) || { parts: [] })));
  return h('div', { class: 'tiles' }, out);
}

// What happened during a step, in a few words
function stepNotes(evs) {
  const out = [];
  for (const e of evs) {
    if (e.type === 'ALERT') {
      const x = explain(e.msg);
      out.push(h('span', { class: `ev ${x.sev}`, title: e.msg }, sevIcon(x.sev), x.title));
    } else if (e.type === 'SCORE') {
      const m = /from (\S+)/.exec(e.msg);
      out.push(h('span', { class: 'ev good', title: e.msg }, `◆ scored${m ? ` at ${m[1]}` : ''}`));
    } else if (e.type === 'CLAW') {
      const m = /claw (OPEN|CLOSED)/.exec(e.msg);
      if (m) out.push(h('span', { class: 'ev', title: e.msg }, m[1] === 'CLOSED' ? 'claw closed' : 'claw opened'));
    } else if (e.type === 'DIST') {
      out.push(h('span', { class: 'ev', title: e.msg }, /wall reset/.test(e.msg) ? 'wall reset' : 'distance reset'));
    }
  }
  return out;
}

function stratDiagnosisPanel(run, p, sr, showPartLabel, focus, view, onMoment) {
  const sev = sr.verdict === 'failed' ? 'bad' : sr.verdict === 'degraded' ? 'warn' : 'good';
  const verdictLabel = sr.verdict === 'failed' ? 'FAILED' : sr.verdict === 'degraded' ? 'ISSUES' : 'PASSED';
  const codeLoc = sr.matchedCode && sr.file ? `${sr.file}:${sr.lineStart}-${sr.lineEnd}` : null;

  const pills = [];
  pills.push(h('span', { class: `strat-pill${sr.abortedEarly ? ' bad' : ''}` },
    `Steps: ${sr.stepsExecuted}/${sr.stepsExpected}`));
  if (sr.grabs && sr.grabs.expected > 0) {
    pills.push(h('span', { class: `strat-pill${sr.grabs.failed > 0 ? ' bad' : ' good'}` },
      `Grabs: ${sr.grabs.ok} ok${sr.grabs.failed ? ` · ${sr.grabs.failed} failed` : ''}`));
  }
  if (sr.scores && sr.scores.expected > 0) {
    const scoreBad = sr.scores.empty > 0 || sr.scores.missed > 0;
    const parts = [`${sr.scores.confirmed} confirmed`];
    if (sr.scores.empty) parts.push(`${sr.scores.empty} empty`);
    if (sr.scores.missed) parts.push(`${sr.scores.missed} missed`);
    pills.push(h('span', { class: `strat-pill${scoreBad ? ' bad' : ' good'}` }, `Scores: ${parts.join(' · ')}`));
  }
  pills.push(h('span', { class: `strat-pill${sr.pointsOff > 0 ? ' warn' : ''}` },
    `Points/angles off: ${sr.pointsOff}`));

  const el = h('section', { class: 'panel strat-panel' },
    h('div', { class: 'strat-head' },
      h('div', { class: 'strat-title-wrap' },
        h('h2', { class: 'panel-title' }, `Strat diagnosis: ${sr.stratName}${showPartLabel ? ` · ${p.label}` : ''}`),
        codeLoc ? h('span', { class: 'strat-code mono' }, codeLoc)
          : h('span', { class: 'strat-code muted' }, 'not matched in src/autons.cpp')),
      h('span', { class: `strat-verdict ${sev}` }, sevIcon(sev), verdictLabel)),
    h('div', { class: 'strat-pills' }, pills));

  // First failure / root cause callout
  if (sr.rootCause) {
    const rc = sr.rootCause;
    const rcSev = sr.verdict === 'failed' ? 'bad' : 'warn';
    const causeList = (rc.causes || []).length
      ? h('ul', { class: 'strat-causes' }, rc.causes.map((c) => h('li', {},
        h('div', {}, h('b', {}, 'Possible cause: '), c.brief, h('span', { class: 'muted' }, ` — ${c.detail}`)),
        c.fix ? h('div', { class: 'strat-fix' }, h('b', {}, 'Try: '), c.fix) : null)))
      : null;

    el.append(h('div', { class: `strat-rc ${rcSev}` },
      h('div', { class: 'strat-rc-head' },
        sevIcon(rcSev),
        h('span', { class: 'strat-rc-tag' }, sr.verdict === 'failed' ? 'FIRST FAILURE' : 'FIRST WARNING'),
        h('b', {}, `Step ${rc.stepN}: “${rc.stepName}”`),
        rc.codeLoc ? h('span', { class: 'strat-code mono' }, rc.codeLoc) : null,
        h('span', { class: 'muted' }, `at ${fmtTime(rc.relT)} in`)),
      h('p', { class: 'strat-rc-what' }, rc.what),
      rc.detail ? h('p', { class: 'strat-rc-detail muted' }, rc.detail) : null,
      causeList,
      h('div', { class: 'f-when' },
        h('button', {
          type: 'button', class: 'when', title: 'Open the charts at this step',
          onclick: () => focus(rc.t0, rc.t1, rc.look && rc.look.length ? rc.look : ['pos', 'drive', 'err', 'claw'], rc.t0),
        }, `Show me · ${fmtTime(rc.relT)} in`),
        onMoment ? h('button', {
          type: 'button', class: 'when all', title: 'Every chart and reading at this moment, and Ask AI',
          onclick: () => onMoment(rc.t0, rc.t1),
        }, 'All graphs at this moment') : null)));
  }

  // Unreached steps callout
  if (sr.abortedEarly && sr.unreached && sr.unreached.length) {
    el.append(h('div', { class: 'strat-unreached' },
      h('b', {}, `Stopped early — never reached ${plural(sr.unreached.length, 'step')}: `),
      sr.unreached.map((u) => `#${u.n} “${u.name}”`).join(', ')));
  }

  // Step-by-step correlation table
  const statusMap = {
    ok: ['good', 'OK'],
    warn: ['warn', 'WARN'],
    fail: ['bad', 'FAIL'],
    skipped: ['skip', 'SKIP'],
  };

  const rows = (sr.steps || []).map((s) => {
    const [sCls, sLbl] = statusMap[s.status] || ['skip', s.status];
    const skipped = s.status === 'skipped';

    // Target / point accuracy cell
    const ptItems = [];
    for (const mv of (s.moves || [])) {
      const mCls = mv.status === 'fail' ? 'flag-text' : mv.status === 'warn' ? 'warn-text' : 'muted';
      const tgt = finite(nn(mv.tx)) && finite(nn(mv.ty)) ? `(${mv.tx}, ${mv.ty})`
        : finite(nn(mv.th)) ? `${mv.th}°` : '';
      const txt = mv.miss ? `${mv.mode}${tgt ? ` ${tgt}` : ''}: ${mv.miss}` : `${mv.mode}${tgt ? ` ${tgt}` : ''} ok`;
      ptItems.push(h('div', {
        class: `strat-mv ${mCls}`,
        title: finite(nn(mv.ex)) ? `Ended at (${mv.ex}, ${mv.ey}) facing ${mv.eth}°` : '',
      }, txt));
    }
    for (const rs of (s.resets || [])) {
      const big = Math.abs(rs.delta) >= 2.0;
      ptItems.push(h('div', { class: `strat-mv ${big ? 'warn-text' : 'muted'}`, title: rs.msg },
        `DIST ${rs.sensor} ${rs.delta >= 0 ? '+' : ''}${rs.delta.toFixed(1)} in`));
    }
    if (!ptItems.length && !skipped) {
      const programmed = (s.targets || []).map((tg) => (tg.kind === 'PTP' ? `PTP (${tg.x}, ${tg.y})` : tg.kind === 'TURN' ? `TURN ${tg.angle}°` : tg.kind)).slice(0, 2);
      ptItems.push(h('span', { class: 'muted' }, programmed.length ? programmed.join(' · ') : '–'));
    }

    // Grab / Score outcome cell
    const gsItems = [];
    if (s.grab) {
      gsItems.push(h('span', { class: `ev ${s.grab.ok ? 'good' : 'bad'}` },
        sevIcon(s.grab.ok ? 'good' : 'bad'), s.grab.text));
    }
    if (s.score) {
      gsItems.push(h('span', { class: `ev ${s.score.ok ? 'good' : 'bad'}` },
        sevIcon(s.score.ok ? 'good' : 'bad'), s.score.text));
    }

    // Issues & causes cell
    const icItems = [];
    for (const iss of (s.issues || [])) {
      icItems.push(h('div', { class: iss.sev === 'fail' ? 'flag-text' : 'warn-text', title: iss.detail || '' },
        sevIcon(iss.sev === 'fail' ? 'bad' : 'warn'), iss.title));
    }
    for (const c of (s.causes || []).slice(0, 2)) {
      icItems.push(h('div', { class: 'cause', title: `${c.detail}${c.fix ? `  Try: ${c.fix}` : ''}` },
        `likely: ${c.brief}`));
    }

    const look = [...new Set(['pos', 'drive', 'err', 'claw', ...(s.causes || []).flatMap((c) => c.look || [])])];
    return h('tr', {
      class: `${skipped ? 'strat-skip' : 'click'}${s.status === 'fail' ? ' flag' : s.status === 'warn' ? ' warn' : ''}`,
      title: skipped ? 'This step in src/autons.cpp was never reached' : 'Click to see this step in the charts · hover to highlight on the field',
      onclick: skipped ? null : () => focus(s.absT0, s.absT1, look, s.absT0),
      onmouseenter: skipped ? null : () => view.step({ n: s.n, name: s.name }, s.absT0, s.absT1),
      onmouseleave: skipped ? null : () => view.unstep(),
    },
    h('td', { class: 'n' }, String(s.n)),
    h('td', { class: 'wrap' },
      h('div', { class: 'strat-step-name' }, s.name),
      h('div', { class: 'strat-step-meta muted' }, [
        s.lineStart ? `L${s.lineStart}` : null,
        !skipped && finite(nn(s.dur)) ? `${fmtTime(s.dur)} (@ ${fmtTime(s.t0)})` : null,
      ].filter(Boolean).join(' · '))),
    h('td', {}, h('span', { class: `strat-st ${sCls}` }, sLbl)),
    h('td', { class: 'wrap' }, ptItems.length ? ptItems : h('span', { class: 'muted' }, '–')),
    h('td', { class: 'wrap happened' }, gsItems.length ? gsItems : h('span', { class: 'muted' }, '–')),
    h('td', { class: 'wrap' }, icItems.length ? icItems : h('span', { class: 'muted' }, skipped ? 'unreached' : '–')));
  });

  el.append(
    h('p', { class: 'panel-sub' }, 'Correlates telemetry against programmed steps, coordinates, grabs, and scores in src/autons.cpp.  Hover a step to see it on the field; click it to zoom the charts.'),
    h('div', { class: 'scroll-x' }, h('table', { class: 'grid strat-steps' },
      h('tr', {},
        h('th', {}, '#'), h('th', {}, 'Strat step'), h('th', {}, 'Status'),
        h('th', {}, 'Points / Moves'), h('th', {}, 'Grab / Score'), h('th', {}, 'Issues & possible causes')),
      rows)));
  return el;
}

function stepsPanel(run, P, rep, focus, view) {
  const has = rep.n > 0;
  const maxD = Math.max(0.1, ...rep.rows.map((r) => Math.max(r.d, finite(r.usual) ? r.usual : 0)));
  // Each event goes with the step line before it in the file - a move's STOP is written just before the next
  // STEP, often with the same time, and belongs to the step that made the move
  const byStep = rep.rows.map(() => []);
  let k = -1;
  for (const e of P.events) {
    if (e.type === 'STEP' && /^step (\d+): (.*?) \|/.test(e.msg)) k++;
    else if (k >= 0) byStep[Math.min(k, byStep.length - 1)].push(e);
  }
  const rows = rep.rows.map((r) => {
    const t0 = P.t0 + r.t0, t1 = P.t0 + r.t1;
    const notes = stepNotes(byStep[r.i]);
    for (const mv of (P.moves || []).filter((m) => m.t >= t0 - 1e-6 && m.t < t1 && m.stopped)) {
      const ms = mv.miss;
      if (!(ms.dist >= 1 || Math.abs(ms.deg) >= 2)) continue;
      notes.push(h('span', { class: 'ev', title: moveText(mv) }, `${MOVE_KIND[mv.mode] || mv.mode} ended ${missText(mv)}`));
    }
    const vs = [];
    if (has) {
      if (r.slow) vs.push(h('div', { class: 'warn-text' }, sevIcon('warn'), `${(r.d - r.usual).toFixed(1)} s slower`));
      else if (r.quick) vs.push(h('div', {}, `${(r.usual - r.d).toFixed(1)} s quicker`));
      else vs.push(h('div', { class: 'muted' }, 'same as usual'));
      if (r.worse) {
        vs.push(h('div', { class: 'warn-text' }, sevIcon('warn'), `ended ${offText(r)} off`));
        if (r.causes.length) vs.push(h('div', { class: 'cause', title: r.causes[0].text }, `likely: ${r.causes[0].brief}`));
      }
      else if (r.drift) vs.push(h('div', { class: 'muted', title: 'An earlier step put it off - this one carried on from there' }, `still ${offText(r)} off`));
    }
    return h('tr', {
      class: `click${r.slow || r.worse ? ' warn' : ''}`, title: 'Click to see this step in the charts',
      onclick: () => focus(t0, t1, [...new Set(['drive', 'err', ...(r.causes || []).flatMap((c) => c.look)])]),
      onmouseenter: () => view.step(r, t0, t1), onmouseleave: () => view.unstep(),
    },
    h('td', { class: 'n' }, String(r.n)),
    h('td', { class: 'wrap' }, r.name),
    h('td', {}, h('div', { class: 'took' },
      h('span', { class: 'num' }, fmtTime(r.d)),
      h('span', { class: 'bar-track' },
        h('span', { class: `bar${r.slow ? ' slow' : ''}`, style: `width:${(r.d / maxD) * 100}%` }),
        has ? h('span', { class: 'bar-usual', style: `left:${(r.usual / maxD) * 100}%` }) : null))),
    has ? h('td', {}, vs) : null,
    h('td', { class: 'wrap happened' }, notes.length ? notes : h('span', { class: 'muted' }, '–')));
  });
  return h('section', { class: 'panel' },
    h('h2', { class: 'panel-title' }, 'How the auton went, step by step'),
    h('p', { class: 'panel-sub' }, has
      ? `Compared with the last ${plural(rep.n, 'other run')} of this auton${codeNote(rep.code)}.  The bar is how long each step took this time, the tick is how long it usually takes.  Hover a step to see it on the field; click it for the charts.`
      : 'Run this auton again and every step will be compared with the earlier runs.  Hover a step to see it on the field; click it for the charts.'),
    h('div', { class: 'scroll-x' }, h('table', { class: 'grid steps' },
      h('tr', {}, h('th', {}, ''), h('th', {}, 'Step'), h('th', {}, 'Took'), has ? h('th', {}, 'Compared with usual') : null, h('th', {}, 'What happened')),
      rows)));
}

function partsPanel(run, findingsOf) {
  const parts = run.parts.filter((p) => (p.mode !== 'X' && p.dur > 0.5) || p.alerts.length);
  return h('section', { class: 'panel' },
    h('h2', { class: 'panel-title' }, 'Parts of this run'),
    h('p', { class: 'panel-sub' }, 'Each time the robot switched between auton, driving and disabled.  Click one to look at just that part.'),
    h('table', { class: 'grid' },
      h('tr', {}, h('th', {}, 'Part'), h('th', {}, 'Length'), h('th', {}, 'Scores'), h('th', {}, 'To check')),
      parts.map((p) => {
        const list = findingsOf.get(p.i);
        return h('tr', { class: 'click', onclick: () => showRun(run.name, p.i) },
          h('td', {}, h('span', { class: `mode-dot ${p.mode}` }), p.label),
          h('td', {}, fmtDur(p.dur)), h('td', {}, String(p.scores.length)),
          h('td', {}, statusBadge({ n: list.length, bad: list.some((f) => f.sev === 'bad') })));
      })));
}

// "Look closer": the charts, built the first time it opens.  focus() opens it at a moment, adding the charts a
// finding points at
function runCloser(run, P, a, b, view, onPick) {
  const kind = P ? P.mode : 'all';
  const prefs = () => S.charts[kind] || DEFAULT_CHARTS[kind] || DEFAULT_CHARTS.all;
  const extra = new Set();
  const markers = run.events.filter((e) => (e.type === 'ALERT' || e.type === 'STEP' || e.type === 'SCORE') && e.t >= a && e.t <= b)
    .map((e) => ({ x: e.t, kind: e.type.toLowerCase(), msg: e.type === 'ALERT' ? `${explain(e.msg).title}  (${e.msg})` : e.msg }));
  const bands = clawBands(run);
  let body = null;

  const build = (range) => {
    if (S.group) S.group.destroy();
    S.group = null;
    body.innerHTML = '';
    const shown = PRESETS.filter((p) => prefs().includes(p.id) || extra.has(p.id));
    const spikeNote = h('span', { class: 'muted' });
    const rebuild = () => build(S.group ? [S.group.x0, S.group.x1] : null);
    body.append(
      h('div', { class: 'toolbar' }, h('span', { class: 'tb-label' }, 'Show'),
        PRESETS.map((p) => h('button', {
          type: 'button', class: 'toggle', 'aria-pressed': String(shown.includes(p)), title: p.caption,
          onclick: () => {
            let list = prefs().slice();
            if (shown.includes(p)) { list = list.filter((x) => x !== p.id); extra.delete(p.id); } else list.push(p.id);
            S.charts[kind] = list;
            store.set('charts2', S.charts);
            rebuild();
          },
        }, p.title))),
      h('div', { class: 'toolbar' }, toolbarSpikes(rebuild), spikeNote,
        h('button', { type: 'button', class: 'ghost', onclick: () => S.group && S.group.reset() }, 'Zoom out'),
        h('span', { class: 'hint' }, HINT)));
    const chartsEl = h('div');
    body.append(chartsEl);
    const g = S.group = new TimeGroup();
    g.setFull(a, b);
    for (const p of shown) {
      const lines = p.series.filter(([k]) => run.cols[k]).map(([k, label]) => ({
        key: k, label, color: colColor(k), dash: !!COLS[k].target, xs: run.t, ys: run.cols[k], scale: COLS[k].scale,
      }));
      g.add(new TimeChart(chartsEl, {
        title: p.title, unit: p.unit, hint: p.hint, caption: p.caption, lines, markers, onPick,
        bands: p.clawBands ? bands : [], bandLabel: p.clawBands ? 'claw closed' : null,
        emptyText: lines.length ? 'No readings here' : 'Not in this log - it was made before this was logged',
      }));
    }
    if (!g.charts.length) chartsEl.append(h('div', { class: 'empty-state' }, 'Pick some charts above.'));
    if (S.spikes.on) {
      const n = markRunSpikes(run, g).filter((s) => s.x >= a && s.x <= b).length;
      spikeNote.textContent = n ? `${plural(n, 'spike')} ringed - hover one for what it was` : 'no spikes';
    }
    g.on('cursor', (x) => view.cursor(x));
    g.on('range', (x0, x1) => view.zoom(x1 - x0 < b - a - 0.01 ? [x0, x1] : null));
    if (range) g.setRange(range[0], range[1]); else g.reset();
  };

  let startRange = null;
  const fold = foldout('Look closer', 'the charts - what every motor and sensor read, moment by moment', (el) => { body = el; build(startRange); });
  return {
    el: fold.el,
    focus(t, t1, look, at = t) {
      let added = false;
      for (const id of look || []) {
        if (PRESET[id] && !prefs().includes(id) && !extra.has(id)) { extra.add(id); added = true; }
      }
      const range = finite(t1) ? [t - 0.4, t1 + 0.4] : [t - 3, t + 3];
      fold.el.open = true;
      if (!fold.isBuilt()) { startRange = range; fold.ensure(); } else if (added) build(range); else S.group.setRange(range[0], range[1]);
      S.group.setCursor(at);
      fold.el.scrollIntoView({ behavior: 'smooth', block: 'start' });
    },
  };
}

// ---------------------------------------------------------------------------
// Everything at one moment: every chart this log has, zoomed to the same few seconds with the moment marked, next
// to every reading right then against what's normal for it in that part of the run - and an AI read of it all
// ---------------------------------------------------------------------------

const MOMENT_SPANS = [1, 2, 4, 8];  // ± seconds the charts show
const BEFORE_S = 0.5;               // the "before" column of the readings
// Readings that are where the robot is or what the driver asked for - never "abnormal" on their own
const NO_FLAG = new Set(['x', 'y', 'theta', 'track', 'lift_tgt', 'arm_tgt', 'joy_ly', 'joy_rx', 'batt', 'batt_mv', 't_drive', 't_lift', 't_arm']);
// What the AI gets every 0.1 s around the moment, raw as logged (see AI_LEGEND)
const AI_COLS = ['vl', 'vr', 'speed', 'side_v', 'turn', 'jolt', 'tilt', 'err1', 'err2', 'lift', 'lift_tgt', 'arm', 'arm_tgt',
  'lift_rpm', 'arm_rpm', 'claw', 'claw_mm', 'drive_ma_l', 'drive_ma_r', 'lift_ma', 'arm_ma', 'drive_lim', 'lift_lim', 'arm_lim', 'temp_lim',
  'batt_mv', 'joy_ly', 'joy_rx', 'x', 'y', 'theta'];
const AI_LEGEND = 'vl/vr drive speed left/right (rpm), speed forward speed and side_v sideways speed (in/s, from odometry), turn turn rate (deg/s), jolt IMU jolt (g), tilt (deg), err1/err2 the current move\'s PID error (in or deg), lift/arm position (deg) with lift_tgt/arm_tgt what the code wants, lift_rpm/arm_rpm motor speed, claw 1 = open 0 = closed, claw_mm claw distance sensor (mm), *_ma motor current (mA), drive_lim/lift_lim/arm_lim how many of those motors were at their current limit (pushing as hard as they are allowed to), temp_lim how many motors were cutting their own power because they were hot, batt_mv battery (mV), joy_ly/joy_rx driver sticks (-127 to 127), x/y odometry (in), theta heading (deg)';
const STEP_M = [['jolt', 'biggest jolt', 'g'], ['slide', 'sideways slide', 'in'], ['push', 'pushing without moving', 's'],
  ['fix', 'distance-reset correction', 'in'], ['wall', 'wall-reset heading correction', 'deg'], ['tilt', 'most tilt', 'deg'],
  ['top', 'top drive speed', 'rpm'], ['batt', 'battery at the start', '%'], ['hot', 'hottest drive motor', 'C'],
  ['lim', 'drive at its current limit', 's'], ['heat', 'a motor cutting power from heat', 's']];

const M = { el: null };

// The moment a finding's time stands for: where the diagnosis put it, else the end of a step, else the alert
const instantOf = (tm) => (tm.at !== undefined ? tm.at : tm.t1 !== undefined ? tm.t1 : tm.t);
function spanFor(tm) {
  if (tm.t1 === undefined) return 2;
  const at = instantOf(tm), need = Math.max(at - tm.t, tm.t1 - at) + 0.3;
  return MOMENT_SPANS.find((s) => s >= need) || MOMENT_SPANS[MOMENT_SPANS.length - 1];
}

const fmtV = (v) => (!finite(v) ? '–' : fmtNum(v, Math.abs(v) >= 100 ? 0 : Math.abs(v) >= 10 ? 1 : 2));
const fmtRel = (dt) => `${dt >= 0 ? '+' : '−'}${Math.abs(dt).toFixed(2)} s`;

// 5th to 95th percentile of every reading in one part of the run - "normal" for the readings table
function partNorms(run, p) {
  run.norms = run.norms || new Map();
  const key = p ? p.i : -1;
  if (run.norms.has(key)) return run.norms.get(key);
  const [i0, i1] = p ? [p.s0, p.s1] : [0, run.t.length];
  const out = {};
  for (const k of Object.keys(COLS)) {
    const col = run.cols[k];
    if (!col) continue;
    const v = Array.from(col.subarray(i0, i1)).filter(finite).sort((x, y) => x - y);
    if (v.length < 10) continue;
    const s = COLS[k].scale || 1;
    out[k] = [v[Math.floor(v.length * 0.05)] * s, v[Math.floor(v.length * 0.95)] * s];
  }
  run.norms.set(key, out);
  return out;
}

// Every reading at t and BEFORE_S before, against its normal range.  Unusual ones first
function readingsAt(run, t) {
  const c = run.cols, i = nearestIndex(run.t, t), j = nearestIndex(run.t, t - BEFORE_S);
  const norm = partNorms(run, partAt(run, t));
  const rows = [];
  for (const k of Object.keys(COLS)) {
    if (!c[k] || !norm[k]) continue;
    const s = COLS[k].scale || 1;
    const now = c[k][i] * s, before = c[k][j] * s, [lo, hi] = norm[k];
    const spread = Math.max(hi - lo, 1e-6), pad = 0.25 * spread;
    let flag = null, score = 0;
    if (COLS[k].limit) { if (now > 0) { flag = k === 'temp_lim' ? 'too hot' : 'at limit'; score = k === 'temp_lim' ? 2 : 1; } }
    else if (k === 'batt_mv' && now < LIMITS.sagV) { flag = 'low'; score = 2; }
    else if (k.startsWith('t_') && now >= LIMITS.hotC) { flag = 'hot'; score = 2; }
    else if (k === 'batt' && now < LIMITS.battLowPct) { flag = 'low'; score = 1; }
    else if (!NO_FLAG.has(k) && finite(now)) {
      if (now > hi + pad) { flag = 'high'; score = (now - hi) / spread; }
      else if (now < lo - pad) { flag = 'low'; score = (lo - now) / spread; }
      else if (finite(before) && Math.abs(now - before) > 0.6 * spread) { flag = now > before ? 'jumped' : 'dropped'; score = (0.5 * Math.abs(now - before)) / spread; }
    }
    rows.push({ k, name: COLS[k].name, unit: COLS[k].unit, now, before, lo, hi, flag, score });
  }
  return [...rows.filter((r) => r.flag).sort((a, b) => b.score - a.score), ...rows.filter((r) => !r.flag)];
}

function doingAt(run, t) {
  const i = nearestIndex(run.t, t), c = run.cols, p = partAt(run, t);
  const out = [];
  if (p) out.push(`${p.label}, ${fmtTime(t - p.t0)} in`);
  if (run.step[i]) out.push(`step “${run.step[i]}”`);
  const mv = moveAt(p, t);
  if (mv) {
    const left = moveMiss(mv, c.x ? c.x[i] : NaN, c.y ? c.y[i] : NaN, c.theta ? c.theta[i] : NaN);
    const togo = [finite(left.dist) ? `${left.dist.toFixed(1)} in` : null, finite(left.deg) ? `${Math.abs(left.deg).toFixed(1)}°` : null].filter(Boolean).join(' and ');
    out.push(t > mv.t1 ? `its move just ended: ${moveText(mv)}`
      : `${MOVE_KIND[mv.mode] || mv.mode} move to ${moveTarget(mv) || 'its target'} (started ${fmtTime(t - mv.t)} ago${togo ? `, ${togo} to go` : ''})`);
  }
  if (run.lstate[i]) out.push(`lift ${run.lstate[i]}${run.side[i] ? ` ${run.side[i]}` : ''}`);
  if (run.dmode[i]) out.push(`drive mode ${run.dmode[i]}`);
  const lim = [['drive_lim', 'drive'], ['lift_lim', 'lift'], ['arm_lim', 'arm']].filter(([k]) => c[k] && c[k][i] > 0).map(([k, name]) => `${c[k][i]} ${name}`);
  if (lim.length) out.push(`at their current limit: ${lim.join(', ')}`);
  if (c.temp_lim && c.temp_lim[i] > 0) out.push(`${plural(c.temp_lim[i], 'motor')} cutting power from heat`);
  if (c.claw && finite(c.claw[i])) {
    out.push(c.claw[i] !== 0 ? 'claw open' : c.claw_mm && c.claw_mm[i] < CLAW.holdMm ? 'claw closed on a pin' : 'claw closed, no pin seen');
  }
  if (c.ctrl && c.ctrl[i] === 0) out.push('controller not connected');
  return out;
}

const eventsNear = (run, t, before, after) => run.events.filter((e) => e.t >= t - before && e.t <= t + after);

// This auton step against the same step in the other runs of the auton, in words - for the AI
function stepVsUsual(run, t, reports) {
  const p = partAt(run, t);
  const rep = p && reports && reports.get(p.i);
  if (!rep || !rep.own) return [];
  const k = p.steps.filter((s) => s.t <= t).length - 1;
  const row = rep.rows[k], m = rep.own.steps[k] && rep.own.steps[k].m;
  if (!row) return [];
  const out = [`Auton step ${row.n} “${row.name}”: took ${fmtTime(row.d)}${finite(row.usual) ? ` (usually ${fmtTime(row.usual)})` : ''}${finite(row.off) ? `, ended ${offText(row)} from where it usually ends` : ''}.`];
  if (m && rep.same.length) {
    const u = (key) => med(rep.same.map((q) => (q.steps[k] && q.steps[k].m ? nn(q.steps[k].m[key]) : NaN)));
    const parts = STEP_M.filter(([key]) => finite(nn(m[key]))).map(([key, label, unit]) => `${label} ${fmtV(nn(m[key]))} ${unit}${finite(u(key)) ? ` (usually ${fmtV(u(key))})` : ''}`);
    if (Array.isArray(m.stop)) parts.unshift(`its move (${m.stop[0]}) stopped ${fmtV(nn(m.stop[1]))} from its target`);
    out.push(`Measured in that step, against the median of the other ${plural(rep.same.length, 'run')}: ${parts.join('; ')}.`);
  }
  return out;
}

// ---- The other runs, for the AI to compare this moment against ----

const CMP_COLS = ['vl', 'vr', 'speed', 'side_v', 'turn', 'jolt', 'tilt', 'err1', 'err2', 'lift', 'arm', 'claw', 'claw_mm', 'drive_ma_l', 'drive_ma_r', 'arm_ma', 'drive_lim', 'batt_mv', 'x', 'y', 'theta'];
const STEP_SERIES = ['speed', 'side_v', 'jolt', 'err1', 'claw_mm', 'x', 'y', 'theta'];
const rawAt = (r, k, i) => {
  const col = r.cols[k], v = col && i >= 0 ? col[i] : NaN;
  return finite(v) ? String(Math.round(v * 100) / 100) : '';
};

function stepMetricsLine(m) {
  if (!m) return 'not measured (an older log)';
  const out = [];
  if (Array.isArray(m.stop)) out.push(`its move (${m.stop[0]}) came to rest ${fmtV(nn(m.stop[1]))} ${/TURN|SWING/.test(m.stop[0]) ? 'deg' : 'in'} from its target`);
  if (Array.isArray(m.aim)) out.push(`its last move to a spot (${m.aim[0]}) was sent to (${fmtV(nn(m.aim[1]))}, ${fmtV(nn(m.aim[2]))})${finite(nn(m.aim[3])) ? `, told to go ${fmtV(nn(m.aim[3]))} in` : ''}`);
  for (const [key, label, unit] of STEP_M) if (finite(nn(m[key]))) out.push(`${label} ${fmtV(nn(m[key]))} ${unit}`);
  return out.join('; ');
}

async function otherRunsContext(run, t, issue, reports) {
  const L = [];
  const p = partAt(run, t);
  const all = S.list ? S.list.runs : [];
  const me = all.find((r) => r.name === run.name);
  const others = all.filter((r) => r.name !== run.name).slice(0, 10);
  const line = (r) => {
    const probs = groupAlerts(r.parts.flatMap((q) => q.alertMsgs || []).map((msg) => ({ msg })))
      .map((x) => `${x.title}${x.times.length > 1 ? ` x${x.times.length}` : ''}`);
    const code = !r.build ? null : r === me ? `code built ${fmtBuild(r.build)}` : me && me.build ? (r.build.id === me.build.id ? 'same code as this run' : `different code (built ${fmtBuild(r.build)})`) : `code built ${fmtBuild(r.build)}`;
    return [fmtWhen(r.mtime), runSummaryLine(r), code, Array.isArray(r.battery) ? `battery ${r.battery[0]}% -> ${r.battery[1]}%` : null,
      probs.length ? `flagged: ${probs.join('; ')}` : 'nothing flagged'].filter(Boolean).join(', ');
  };
  L.push('', '=== Other runs ===');
  if (me) L.push(`This run (${runLabel(run.name)}): ${line(me)}.`);
  if (others.length) {
    L.push(`The other ${plural(others.length, 'run')} on this laptop, newest first:`);
    for (const r of others) L.push(`- ${runLabel(r.name)}: ${line(r)}.`);
  } else {
    L.push('There are no other runs to compare with yet.');
  }

  // The same auton: every step against usual, then this step in each of the other runs of it
  const rep = p && reports && reports.get(p.i);
  if (p && p.mode === 'A' && rep && rep.own && rep.same.length) {
    L.push('', `This auton step by step, against the median of the other ${plural(rep.same.length, 'run')} of it (${rep.same.map((q) => runLabel(q.run)).join(', ')})${codeNote(rep.code)}:`);
    for (const r of rep.rows) {
      L.push(`- step ${r.n} “${r.name}”: took ${fmtTime(r.d)}${finite(r.usual) ? ` (usually ${fmtTime(r.usual)})` : ''}${finite(r.off) ? `, ended ${offText(r)} from where it usually ends` : ''}${r.worse ? '  <- this step put it off' : ''}`);
    }
    const k = p.steps.filter((s) => s.t <= t).length - 1;
    if (k >= 0) {
      const into = t - p.steps[k].t;
      const loaded = (await Promise.all(rep.same.map((q) => getRun(q.run).then((r2) => ({ q, r2 }), () => null)))).filter(Boolean);
      const runs = [{ label: `${runLabel(run.name)}*`, r2: run, p2: p, m: rep.own.steps[k] && rep.own.steps[k].m },
        ...loaded.map(({ q, r2 }) => ({ label: runLabel(q.run), r2, p2: r2.parts[q.part], m: q.steps[k] && q.steps[k].m }))]
        .filter((x) => x.p2 && x.p2.steps[k]);
      const cols = CMP_COLS.filter((c) => run.cols[c]);
      L.push('', `Step ${k + 1} “${p.steps[k].name}” in each run, ${into.toFixed(2)} s after the step started - the same point as this moment (* = this run, columns as above):`,
        ['run', ...cols].join(','));
      for (const x of runs) L.push([x.label, ...cols.map((c) => rawAt(x.r2, c, nearestIndex(x.r2.t, x.p2.steps[k].t + into)))].join(','));
      L.push('', `What was measured in step ${k + 1} in each run:`);
      for (const x of runs) {
        const dur = (x.p2.steps[k + 1] ? x.p2.steps[k + 1].t : x.p2.t1) - x.p2.steps[k].t;
        L.push(`- ${x.label}: took ${fmtTime(dur)}; ${stepMetricsLine(x.m)}`);
      }
      const sc = STEP_SERIES.filter((c) => run.cols[c]);
      L.push('', `Step ${k + 1} every 0.25 s from its start, in each run (s = seconds into the step):`, ['run', 's', ...sc].join(','));
      for (const x of runs) {
        const s0 = x.p2.steps[k].t, s1 = x.p2.steps[k + 1] ? x.p2.steps[k + 1].t : x.p2.t1;
        for (let u = 0; s0 + u <= s1 + 1e-6 && u <= 6; u += 0.25) {
          L.push([x.label, u.toFixed(2), ...sc.map((c) => rawAt(x.r2, c, nearestIndex(x.r2.t, s0 + u)))].join(','));
        }
      }
    }
  }

  // Claw: how many pins each run grabbed and dropped, and the viewer's diagnosis of every drop
  const closed = run.cols.claw && run.cols.claw[nearestIndex(run.t, t)] === 0;
  if (((issue && issue.f && issue.f.key) || '').startsWith('clawdrop|') || closed) {
    const withDrops = others.filter((r) => r.parts.some((q) => (q.alertMsgs || []).some((m) => DROP_RE.test(m)))).slice(0, 6);
    const loaded = (await Promise.all(withDrops.map((r) => getRun(r.name).catch(() => null)))).filter(Boolean);
    L.push('', 'Claw - pins grabbed and dropped, in this run and the other runs that dropped one:');
    for (const r2 of [run, ...loaded]) {
      const ds = r2.events.filter((e) => e.type === 'ALERT' && DROP_RE.test(e.msg)).map((e) => diagnoseDrop(r2, e.t)).filter(Boolean);
      const real = ds.filter((d) => d.glitch === null);
      L.push(`- ${runLabel(r2.name)}${r2 === run ? ' (this run)' : ''}: ${plural(clawHolds(r2).length, 'grab')}, ${plural(real.length, 'drop')}${ds.length > real.length ? `, ${plural(ds.length - real.length, 'sensor flicker')} (not a real drop)` : ''}`);
      for (const d of real) {
        const p2 = partAt(r2, d.t);
        L.push(`    ${p2 ? `${p2.label} ${fmtTime(d.t - p2.t0)} in` : fmtTime(d.t)}: ${d.causes.length ? d.causes.slice(0, 2).map((c) => c.brief).join(', ') : 'nothing unusual'}; held it ${d.heldS.toFixed(1)} s${d.step ? `, during “${d.step}”` : ''}`);
      }
    }
    const clean = others.length - withDrops.length;
    if (clean > 0) L.push(`The other ${plural(clean, 'run')} dropped nothing.`);
  }
  return L;
}

// Everything the AI gets about one moment, as text - this run's readings, then the other runs
async function momentContext(run, t, issue, reports, stratMap = null) {
  const p = partAt(run, t);
  const L = [`${runLabel(run.name)}${p ? `, ${p.label} (${MODE_NAME[p.mode] || p.mode})` : ''}.  The moment is ${p ? `${(t - p.t0).toFixed(2)} s into it` : `${t.toFixed(2)} s into the run`}.`];
  const sr = p && stratMap ? stratMap[String(p.i)] : null;
  if (sr) {
    L.push('', `Strat correlation (${sr.stratName}${sr.matchedCode && sr.file ? `, ${sr.file}:${sr.lineStart}-${sr.lineEnd}` : ''}): verdict ${sr.verdict.toUpperCase()}, steps ${sr.stepsExecuted}/${sr.stepsExpected}, grabs ${sr.grabs.ok} ok / ${sr.grabs.failed} failed, scores ${sr.scores.confirmed} confirmed / ${sr.scores.empty} empty / ${sr.scores.missed} missed, points/angles off ${sr.pointsOff}.`);
    if (sr.rootCause) {
      const rc = sr.rootCause;
      L.push(`First failure in strat: Step ${rc.stepN} “${rc.stepName}” (${rc.codeLoc || '?'} at ${rc.relT}s): ${rc.what}. ${rc.detail || ''}`);
      for (const c of (rc.causes || []).slice(0, 3)) L.push(`  - possible cause: ${c.brief} (${c.detail})`);
    }
    if (sr.abortedEarly && sr.unreached && sr.unreached.length) {
      L.push(`Unreached steps (${sr.unreached.length}): ${sr.unreached.map((u) => `#${u.n} ${u.name}`).join(', ')}.`);
    }
    const activeStep = (sr.steps || []).find((s) => s.status !== 'skipped' && s.absT0 <= t + 0.05 && t <= s.absT1 + 0.05);
    if (activeStep) {
      const bits = [activeStep.status.toUpperCase()];
      if (activeStep.grab) bits.push(`grab: ${activeStep.grab.text}`);
      if (activeStep.score) bits.push(`score: ${activeStep.score.text}`);
      for (const iss of activeStep.issues || []) bits.push(iss.title);
      L.push(`At this moment, strat is in Step ${activeStep.n} “${activeStep.name}”${activeStep.lineStart ? ` (src/autons.cpp:${activeStep.lineStart})` : ''}: ${bits.join(' | ')}.`);
    }
  }
  if (issue) {
    const dt = issue.t - t;
    L.push(`The viewer flagged: ${issue.f.title}${Math.abs(dt) > 0.02 ? ` (flagged at ${fmtRel(dt)} from this moment)` : ''}.`);
    if (issue.f.why) L.push(`Its diagnosis: ${issue.f.lead ? `${issue.f.lead}: ` : ''}${issue.f.why}`);
    for (const d of issue.f.details || []) L.push(`  - at ${fmtRel(instantOf(d) - t)}: ${d.text}`);
    if (issue.f.fix) L.push(`Its suggestion: ${issue.f.fix}`);
  } else {
    L.push('The team picked this moment themselves - the viewer flagged nothing here.');
  }
  L.push(`Doing: ${doingAt(run, t).join('; ')}.`);
  L.push(...stepVsUsual(run, t, reports));
  const mvs = p && p.moves ? p.moves.filter((mv) => mv.t1 >= t - 5 && mv.t <= t + 2) : [];
  if (mvs.length) {
    L.push('', 'The auton\'s moves from -5 s to +2 s - where each was sent and where it came to rest (x, y in inches; left / right facing the way it travelled):');
    for (const mv of mvs) L.push(`${fmtRel(mv.t - t)} to ${fmtRel(mv.t1 - t)}: ${moveText(mv)}`);
  }
  L.push('', `Readings ${BEFORE_S} s before -> at the moment; normal = 5th to 95th percentile in this part of the run:`);
  for (const r of readingsAt(run, t)) {
    L.push(`- ${r.name}${r.unit ? ` (${r.unit})` : ''}: ${fmtV(r.before)} -> ${fmtV(r.now)}; normal ${fmtV(r.lo)} to ${fmtV(r.hi)}${r.flag ? `  [${r.flag.toUpperCase()}]` : ''}`);
  }
  const cols = AI_COLS.filter((k) => run.cols[k]);
  L.push('', `Every 0.1 s from -2 s to +1 s (t = seconds from the moment).  Columns: ${AI_LEGEND}.`, ['t', ...cols].join(','));
  for (let n = -20; n <= 10; n++) {
    const i = nearestIndex(run.t, t + n / 10);
    if (i < 0 || Math.abs(run.t[i] - (t + n / 10)) > 0.06) continue;
    L.push([(n / 10).toFixed(1), ...cols.map((k) => { const v = run.cols[k][i]; return finite(v) ? String(Math.round(v * 100) / 100) : ''; })].join(','));
  }
  L.push('', 'Events the robot logged from -5 s to +2 s:');
  for (const e of eventsNear(run, t, 5, 2)) L.push(`${fmtRel(e.t - t)} ${e.type} ${e.msg}`);
  L.push(...await otherRunsContext(run, t, issue, reports));
  return L.join('\n');
}

// ---- Ask AI: the page asks this viewer, which asks OpenRouter with the key it keeps (runviewer.py, class AI) ----

async function aiCall(path, body) {
  const r = await fetch(`api/ai/${path}`, {
    method: body ? 'POST' : 'GET', cache: 'no-store',
    headers: { 'X-Runviewer': '1', ...(body ? { 'Content-Type': 'application/json' } : {}) },
    body: body ? JSON.stringify(body) : undefined,
  });
  let data = {};
  try { data = await r.json(); } catch { /* not JSON */ }
  if (r.status === 404) throw new Error('This viewer is older than the page - stop it (Ctrl+C) and run python3 tools/runviewer.py again.');
  if (!r.ok) throw new Error(data.error || `The viewer said ${r.status}`);
  return data;
}

// The model's answer, with **bold** and "- " bullets - built as elements, never as HTML
function answerEls(text) {
  const out = [];
  let list = null;
  const inline = (s) => s.split(/(\*\*[^*]+\*\*)/g).map((x) => (/^\*\*[^*]+\*\*$/.test(x) ? h('b', {}, x.slice(2, -2)) : x));
  for (const raw of text.split('\n')) {
    const line = raw.trim();
    if (!line) { list = null; continue; }
    const m = /^(?:[-*•]|\d+\.)\s+(.*)$/.exec(line);
    if (m) {
      if (!list) out.push((list = h('ul', {})));
      list.append(h('li', {}, inline(m[1])));
    } else {
      list = null;
      out.push(h('p', {}, inline(line.replace(/^#+\s*/, ''))));
    }
  }
  return out;
}

// getContext() gives the text about the current moment.  reset() when the moment changes
function aiBox(getContext) {
  const el = h('section', { class: 'm-sec ai' });
  const question = h('input', { type: 'text', class: 'ai-q', placeholder: 'Ask something specific (optional) - e.g. was this the driver?', 'aria-label': 'Your question for the AI' });
  const answer = h('div', { class: 'ai-answer' });
  let token = 0;

  const ask = async (fresh = false) => {
    const my = ++token;
    const started = Date.now();
    const tick = h('span', {}, 'Gathering this moment and the other runs… ');
    answer.replaceChildren(h('p', { class: 'muted' }, tick));
    let label = 'Gathering this moment and the other runs…';
    const timer = setInterval(() => { tick.textContent = `${label} ${((Date.now() - started) / 1000).toFixed(0)} s`; }, 1000);
    try {
      const context = await getContext();
      if (my !== token) return;
      label = 'Asking…';
      tick.textContent = label;
      const r = await aiCall('ask', { context, question: question.value.trim(), fresh });
      if (my !== token) return;
      const meta = [r.model, r.tokens ? `${r.tokens.toLocaleString()} tokens` : null, finite(r.cost) ? `$${r.cost.toFixed(4)}` : null, r.cached ? 'saved answer - free' : null].filter(Boolean);
      answer.replaceChildren(h('div', { class: 'ai-text' }, answerEls(r.text)),
        h('div', { class: 'ai-meta muted' }, meta.join(' · '), ' · ',
          h('button', { type: 'button', class: 'link', onclick: () => ask(true) }, 'ask again')),
        h('p', { class: 'ai-warn muted' }, 'An AI read of the numbers - it can be wrong.  Check it against the charts.'),
        h('details', { class: 'ai-sent' }, h('summary', {}, `What was sent (${Math.round(context.length / 1000)}k characters)`), h('pre', {}, context)));
    } catch (e) {
      if (my === token) answer.replaceChildren(h('p', { class: 'warn-text' }, e.message));
    } finally {
      clearInterval(timer);
    }
  };

  const keyForm = (msg) => {
    const input = h('input', { type: 'password', class: 'ai-q', placeholder: 'sk-or-…', autocomplete: 'off', 'aria-label': 'OpenRouter API key' });
    const note = h('p', { class: 'muted' }, msg || 'Paste your OpenRouter key once.  It is saved on this laptop (~/.config/runviewer, outside the repo) and never shown in the page again.');
    const save = async () => {
      try { await aiCall('key', { key: input.value.trim() }); S.ai = null; render(); } catch (e) { note.textContent = e.message; note.className = 'warn-text'; }
    };
    input.addEventListener('keydown', (e) => { if (e.key === 'Enter') save(); });
    el.replaceChildren(h('h3', {}, 'Ask AI'), note, h('div', { class: 'ai-row' }, input, h('button', { type: 'button', class: 'primary', onclick: save }, 'Save key')));
  };

  const render = async () => {
    el.replaceChildren(h('h3', {}, 'Ask AI'), h('p', { class: 'muted' }, 'Checking for an OpenRouter key…'));
    let st;
    try { st = await (S.ai = S.ai || aiCall('status')); } catch (e) { S.ai = null; el.replaceChildren(h('h3', {}, 'Ask AI'), h('p', { class: 'warn-text' }, e.message)); return; }
    if (!st.ready) { keyForm(); return; }
    question.onkeydown = (e) => { if (e.key === 'Enter') ask(); };
    const forget = st.source === 'file' ? h('button', { type: 'button', class: 'link', onclick: async () => { await aiCall('key', { forget: true }); S.ai = null; render(); } }, 'forget the key') : null;
    el.replaceChildren(
      h('h3', {}, 'Ask AI'),
      h('p', { class: 'muted' }, `Sends this moment's readings, the viewer's diagnosis and your other runs to ${st.model} through OpenRouter - about $0.002 a question.`),
      h('div', { class: 'ai-row' }, question, h('button', { type: 'button', class: 'primary', onclick: () => ask() }, 'Ask AI')),
      answer,
      forget ? h('div', { class: 'ai-meta muted' }, forget) : null);
  };
  render();
  return { el, reset() { token++; answer.replaceChildren(); } };
}

// ---- The view ----

function closeMoment() {
  if (!M.el) return;
  M.group.destroy();
  M.el.remove();
  M.el = null;
  document.body.classList.remove('no-scroll');
  document.removeEventListener('keydown', M.keys, true);
  TIP.hide();
}

// issues: [{ t, f }] sorted by t - the findings on the page, one per time.  k: which one t is, -1 for none
function openMoment(run, t, { issues = [], k = -1, span = 2, reports = null, stratMap = null } = {}) {
  closeMoment();
  let at = t, cur = k >= 0 ? issues[k] : null;
  const g = M.group = new TimeGroup();
  g.setFull(run.t0, run.t1);

  const titleEl = h('div', { class: 'm-title' });
  const navEl = h('span', { class: 'm-count muted' });
  const prevBtn = h('button', { type: 'button', class: 'ghost', onclick: () => step(-1) }, '◀ Previous issue');
  const nextBtn = h('button', { type: 'button', class: 'ghost', onclick: () => step(1) }, 'Next issue ▶');
  const spanBtns = MOMENT_SPANS.map((s) => h('button', { type: 'button', onclick: () => setSpan(s) }, `±${s} s`));
  const doingEl = h('section', { class: 'm-sec' });
  const readEl = h('section', { class: 'm-sec' });
  const eventsEl = h('section', { class: 'm-sec' });
  const ai = aiBox(() => momentContext(run, at, cur, reports, stratMap));
  const grid = h('div', { class: 'm-grid' });

  M.el = h('div', { class: 'moment', role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Everything at this moment' },
    h('header', { class: 'm-head' }, titleEl,
      h('div', { class: 'm-nav' },
        prevBtn, navEl, nextBtn, h('span', { class: 'sep' }),
        h('button', { type: 'button', class: 'ghost', title: 'Earlier (← key, shift for 0.5 s)', onclick: () => move(-0.1) }, '◀ 0.1 s'),
        h('button', { type: 'button', class: 'ghost', title: 'Later (→ key, shift for 0.5 s)', onclick: () => move(0.1) }, '0.1 s ▶'),
        h('span', { class: 'seg', role: 'group', 'aria-label': 'How much the charts show' }, spanBtns),
        h('button', { type: 'button', class: 'ghost close', onclick: closeMoment, 'aria-label': 'Close (Esc)' }, '✕ Close'))),
    h('div', { class: 'm-body' },
      h('aside', { class: 'm-side' }, doingEl, ai.el, readEl, eventsEl),
      h('div', { class: 'm-main' },
        h('p', { class: 'm-hint muted' }, 'The blue line is the moment - click any chart to move it.  Drag across a chart to zoom in, double-click to zoom out.'),
        grid)));
  document.body.append(M.el);
  document.body.classList.add('no-scroll');

  // Every chart this log has data for, small
  const markers = run.events.filter((e) => e.type === 'ALERT' || e.type === 'STEP' || e.type === 'SCORE')
    .map((e) => ({ x: e.t, kind: e.type.toLowerCase(), msg: e.type === 'ALERT' ? `${explain(e.msg).title}  (${e.msg})` : e.msg }));
  const bands = clawBands(run);
  for (const p of PRESETS) {
    const lines = p.series.filter(([key]) => run.cols[key] && run.cols[key].some(finite)).map(([key, label]) => ({
      key, label, color: colColor(key), dash: !!COLS[key].target, xs: run.t, ys: run.cols[key], scale: COLS[key].scale,
    }));
    if (!lines.length) continue;
    g.add(new TimeChart(grid, {
      title: p.title, unit: p.unit, hint: p.caption, lines, markers, height: 112,
      bands: p.clawBands ? bands : [], bandLabel: p.clawBands ? 'claw closed' : null,
      onPick: (x) => setAt(x, cur && Math.abs(cur.t - x) < 3 ? cur : null),
    }));
  }
  g.on('cursor', (x) => { if (x === null) queueMicrotask(() => { if (g.cursor === null && M.group === g) g.setCursor(at); }); });

  function setSpan(s) {
    span = s;
    spanBtns.forEach((b, n) => b.classList.toggle('on', MOMENT_SPANS[n] === s));
    g.setRange(at - s, at + s);
  }

  function setAt(x, issue) {
    at = clamp(x, run.t0, run.t1);
    if (issue !== undefined) cur = issue;
    g.setPin(at);
    g.setCursor(at);
    if (at < g.x0 || at > g.x1) g.setRange(at - span, at + span);
    ai.reset();

    const idx = cur ? issues.indexOf(cur) : -1;
    const p = partAt(run, at);
    const where = `${runLabel(run.name)} · ${p ? `${p.label} · ${fmtTime(at - p.t0)} in` : fmtTime(at)}`;
    titleEl.replaceChildren(
      cur ? sevIcon(cur.f.sev) : null,
      h('b', {}, cur ? cur.f.title : 'Everything at this moment'),
      h('span', { class: 'm-where' }, cur && Math.abs(cur.t - at) > 0.02 ? `${where} (${fmtRel(at - cur.t)} from the issue)` : where));
    navEl.textContent = issues.length ? (idx >= 0 ? `issue ${idx + 1} of ${issues.length}` : `${plural(issues.length, 'issue')}`) : 'no issues';
    prevBtn.disabled = !issues.some((x) => x.t < at - 1e-6);
    nextBtn.disabled = !issues.some((x) => x.t > at + 1e-6);

    doingEl.replaceChildren(h('h3', {}, 'What it was doing'), h('p', {}, doingAt(run, at).join(' · ') || '–'),
      cur && cur.f.why ? h('p', { class: 'm-why' }, cur.f.lead ? h('b', {}, `${cur.f.lead}: `) : null, cur.f.why) : null);

    const rows = readingsAt(run, at);
    const flagged = rows.filter((r) => r.flag).length;
    readEl.replaceChildren(
      h('h3', {}, 'Every reading right then'),
      h('p', { class: 'muted' }, flagged ? `${plural(flagged, 'reading')} out of the ordinary, first.  “Normal” is what it read most of this ${p ? p.label.replace(/ \d+$/, '').toLowerCase() : 'run'}.` : `Nothing out of the ordinary for this ${p ? p.label.replace(/ \d+$/, '').toLowerCase() : 'run'}.`),
      h('table', { class: 'readings' },
        h('tr', {}, h('th', {}, ''), h('th', {}, `${BEFORE_S} s before`), h('th', {}, 'Now'), h('th', {}, 'Normal')),
        rows.map((r) => h('tr', { class: r.flag ? 'flag' : '' },
          h('td', {}, r.name, r.flag ? h('span', { class: 'flag-tag' }, ` ▲ ${r.flag}`) : null),
          h('td', {}, fmtV(r.before)),
          h('td', { class: 'now' }, fmtV(r.now), r.unit ? h('span', { class: 'unit' }, ` ${r.unit}`) : null),
          h('td', { class: 'muted' }, `${fmtV(r.lo)} to ${fmtV(r.hi)}`)))));

    const evs = eventsNear(run, at, 4, 2).slice(-40);
    eventsEl.replaceChildren(h('h3', {}, 'What the robot logged around then'),
      evs.length ? h('ol', { class: 'm-events' }, evs.map((e) => h('li', {
        class: e.type === 'ALERT' ? 'alert' : '', title: `Move the moment here - ${e.msg}`, onclick: () => setAt(e.t, issues.find((x) => Math.abs(x.t - e.t) < 0.3) || null),
      }, h('span', { class: 't' }, fmtRel(e.t - at)), h('span', {}, h('span', { class: 'kind' }, e.type === 'ALERT' ? '!!' : e.type), e.type === 'ALERT' ? explain(e.msg).title : e.msg))))
        : h('p', { class: 'muted' }, 'Nothing within 4 s.'));
  }

  function step(dir) {
    const next = dir > 0 ? issues.find((x) => x.t > at + 1e-6) : [...issues].reverse().find((x) => x.t < at - 1e-6);
    if (!next) return;
    setAt(next.t, next);
    setSpan(spanFor(next.tm));
  }
  function move(dt) { setAt(at + dt, cur); }

  M.keys = (e) => {
    if (/INPUT|TEXTAREA|SELECT/.test(document.activeElement.tagName)) { if (e.key === 'Escape') document.activeElement.blur(); return; }
    if (e.key === 'Escape') { e.stopPropagation(); closeMoment(); }
    else if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') { e.preventDefault(); move((e.key === 'ArrowLeft' ? -1 : 1) * (e.shiftKey ? 0.5 : 0.05)); }
  };
  document.addEventListener('keydown', M.keys, true);

  setAt(t, cur);
  setSpan(span);
  M.el.querySelector('.close').focus();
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

const MAIN_KINDS = new Set(['MODE', 'AUTON', 'DEV', 'E', 'ALERT', 'STEP', 'SCORE']);

function eventsFold(run, a, b, focus) {
  const evs = run.events.filter((e) => e.t >= a && e.t <= b);
  return foldout('Every event', `all ${evs.length} things the robot wrote down, in order`, (body) => {
    const listEl = h('ol', { class: 'list' });
    const fill = () => {
      listEl.innerHTML = '';
      const shown = evs.filter((e) => S.eventsAll || MAIN_KINDS.has(e.type)).slice(0, 3000);
      listEl.append(...shown.map((e) => {
        const p = run.parts[e.part];
        return h('li', { class: e.type === 'ALERT' ? 'alert' : '', title: 'Show this moment in the charts', onclick: () => focus(e.t) },
          h('span', { class: 't' }, p ? `${p.label.replace(/ \d+$/, '')} ${fmtTime(e.t - p.t0)}` : fmtTime(e.t)),
          h('span', {}, h('span', { class: 'kind' }, e.type === 'ALERT' ? '!!' : e.type), e.msg));
      }));
    };
    body.append(h('div', { class: 'toolbar' },
      h('select', { 'aria-label': 'Which events', onchange: (e) => { S.eventsAll = e.target.value === 'all'; fill(); } },
        h('option', { value: 'main', selected: !S.eventsAll }, 'Alerts, steps, scores, start and end'),
        h('option', { value: 'all', selected: S.eventsAll }, 'Everything'))),
    listEl);
    fill();
  });
}

// Rings on every chart line's spikes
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

// ---------------------------------------------------------------------------
// Compare view - runs of the same auton side by side, lined up at the moment each auton started
// ---------------------------------------------------------------------------

function autonGroups() {
  const groups = new Map();
  for (const r of S.list.runs) {
    r.parts.forEach((q, i) => {
      const sig = partSig(q);
      if (!sig) return;
      let g = groups.get(sig);
      if (!g) groups.set(sig, (g = { sig, names: q.steps.map((s) => s[0]), name: null, items: [] }));
      g.name = g.name || q.name || null;
      g.items.push({ run: r.name, part: i, mtime: r.mtime, label: runLabel(r.name), build: r.build || null, short: shortFromSummary(q), alertMsgs: q.alertMsgs || [] });
    });
  }
  return [...groups.values()];  // newest first, since the run list is
}

const groupLabel = (g) => `${g.name ? `${g.name}: ` : ''}${g.names[0]} … ${g.names[g.names.length - 1]}  (${plural(g.names.length, 'step')}, ${plural(g.items.length, 'run')})`;

function cmpSelection(g) {
  let on = (S.cmp.on[g.sig] || []).filter((s) => g.items.some((it) => it.run === s.run && it.part === s.part));
  if (!on.length) on = g.items.slice(0, 6).map((it, k) => ({ run: it.run, part: it.part, slot: k }));
  S.cmp.on[g.sig] = on;
  return on;
}

function toggleCmp(g, it) {
  const on = cmpSelection(g);
  const k = on.findIndex((s) => s.run === it.run && s.part === it.part);
  if (k >= 0) {
    if (on.length === 1) return;
    on.splice(k, 1);
  } else {
    if (on.length >= 8) { alert('Up to 8 at once - turn one off first.'); return; }
    const used = new Set(on.map((s) => s.slot));
    let slot = 0;
    while (used.has(slot)) slot++;
    on.push({ run: it.run, part: it.part, slot });
  }
  store.set('cmpOn', S.cmp.on);
  showCompare();
}

// How much the runs differ at each step, from the run list alone
function compareReport(items) {
  const spans = items.map((it) => stepSpans(it.short));
  const N = Math.min(...spans.map((s) => s.length));
  const rows = [];
  let prevOffs = items.map(() => ({ dx: 0, dy: 0, dth: 0 }));
  for (let i = 0; i < N; i++) {
    const per = spans.map((s) => s[i]);
    const ds = per.map((e) => e.t1 - e.t0);
    const ok = per.map((e) => finite(e.x) && finite(e.y));
    const dist = (p, q) => Math.hypot(p.x - q.x, p.y - q.y);
    let apart = 0;
    per.forEach((p, j) => per.forEach((q, k) => { if (ok[j] && ok[k]) apart = Math.max(apart, dist(p, q)); }));
    const deg = angleSpread(per.map((e) => e.theta).filter(finite));
    // The odd one out: with it left out, the rest agree
    let odd = null, oddD = 0;
    if (per.length >= 3 && apart > LIMITS.spreadIn) {
      const mx = med(per.map((e) => e.x)), my = med(per.map((e) => e.y));
      let far = -1, farD = -1;
      per.forEach((e, k) => { const d = Math.hypot(e.x - mx, e.y - my); if (ok[k] && d > farD) { far = k; farD = d; } });
      let rest = 0;
      per.forEach((p, j) => per.forEach((q, k) => { if (j !== far && k !== far && ok[j] && ok[k]) rest = Math.max(rest, dist(p, q)); }));
      if (rest <= LIMITS.spreadIn) {
        odd = far;
        oddD = med(per.filter((_, k) => k !== far).map((q) => dist(per[far], q)));
      }
    }
    // each run's offset from the middle of the pack, and whether this step changed it much
    const mx = med(per.map((e) => e.x)), my = med(per.map((e) => e.y));
    const mth = per[0].theta + med(per.map((e) => angDiff(e.theta, per[0].theta)));
    const offs = per.map((e) => ({ dx: e.x - mx, dy: e.y - my, dth: angDiff(e.theta, mth) }));
    const grew = offs.some((o, k) => {
      const p = prevOffs[k];
      return finite(o.dx) && (Math.hypot(o.dx - p.dx, o.dy - p.dy) > LIMITS.spreadIn || Math.abs(o.dth - p.dth) > LIMITS.spreadDeg);
    });
    prevOffs = offs.map((o) => ({ dx: finite(o.dx) ? o.dx : 0, dy: finite(o.dy) ? o.dy : 0, dth: finite(o.dth) ? o.dth : 0 }));
    rows.push({
      i, n: i + 1, name: items[0].short.steps[i].name, per, ds, apart, deg, odd, oddD, grew,
      t0: Math.min(...per.map((e) => e.t0)), t1: Math.max(...per.map((e) => e.t1)),
      tSpread: Math.max(...ds) - Math.min(...ds), split: apart > LIMITS.spreadIn || deg > LIMITS.spreadDeg,
    });
  }
  return { rows, durs: items.map((it) => it.short.dur), first: rows.find((r) => r.split && r.grew) || rows.find((r) => r.split) || null };
}

// The smallest arc that holds every heading - 358° and 2° are 4° apart, not 356°.
function angleSpread(degs) {
  if (degs.length < 2) return 0;
  const a = degs.map((d) => ((d % 360) + 360) % 360).sort((p, q) => p - q);
  let gap = a[0] + 360 - a[a.length - 1];
  for (let i = 1; i < a.length; i++) gap = Math.max(gap, a[i] - a[i - 1]);
  return 360 - gap;
}

async function showCompare() {
  S.view = 'compare';
  document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('on', b.dataset.view === 'compare'));
  setHash();
  renderSidebar();
  const token = ++S.token;
  const main = clearMain();
  main.append(h('div', { class: 'head' }, h('div', { class: 'titles' }, h('h1', {}, 'Compare autons'),
    h('div', { class: 'meta' }, 'Runs of the same auton side by side, lined up from the moment each one started - does it do the same thing every time, and if not, where does it change?'))));

  const groups = S.list ? autonGroups() : [];
  if (!groups.length) {
    main.append(h('div', { class: 'empty-state' }, h('h2', {}, 'No autons to compare yet'),
      h('p', {}, 'Autons show up here once they have telemetry.step("…") lines and have run at least once with the SD card in.')));
    return;
  }
  const g = groups.find((x) => x.sig === S.cmp.sig) || groups[0];
  const on = cmpSelection(g);
  const items = on.map((s) => ({ ...g.items.find((it) => it.run === s.run && it.part === s.part), slot: s.slot, color: THEME.series[s.slot] }))
    .sort((p, q) => p.mtime - q.mtime || p.run.localeCompare(q.run) || p.part - q.part);  // oldest to newest

  main.append(h('section', { class: 'panel cmp-pick' },
    groups.length > 1
      ? h('label', { class: 'cmp-group' }, h('span', { class: 'tb-label' }, 'Auton'),
        h('select', { onchange: (e) => { S.cmp.sig = e.target.value; store.set('cmpSig', S.cmp.sig); showCompare(); } },
          groups.map((x) => h('option', { value: x.sig, selected: x === g }, groupLabel(x)))))
      : h('div', { class: 'cmp-group' }, h('span', { class: 'tb-label' }, 'Auton'), h('b', {}, groupLabel(g))),
    h('div', { class: 'run-chips' }, h('span', { class: 'tb-label' }, 'Runs'), g.items.map((it) => {
      const sel = on.find((s) => s.run === it.run && s.part === it.part);
      const alerts = groupAlerts(it.alertMsgs.map((msg) => ({ msg })));
      return h('button', {
        type: 'button', class: 'run-chip', 'aria-pressed': String(!!sel), onclick: () => toggleCmp(g, it),
        title: sel ? 'Click to leave this run out' : 'Click to add this run',
      },
      h('span', { class: `swatch${sel ? '' : ' empty'}`, style: sel ? `background:${THEME.series[sel.slot]}` : null }),
      it.label, h('span', { class: 'muted' }, fmtDur(it.short.dur)),
      alerts.length ? statusBadge({ n: alerts.length, bad: alerts.some((f) => f.sev === 'bad') }) : null);
    }))));

  const left = h('div', { class: 'col' });
  const side = h('aside', { class: 'side' });
  main.append(h('div', { class: 'split' }, left, side));
  const rep = compareReport(items);
  const view = cmpField(items, side);
  const closer = cmpCloser(items, view);
  left.append(cmpVerdict(items, rep, closer.focus), cmpSteps(items, rep, closer.focus, view), closer.el);

  const runs = await Promise.all(items.map((it) => getRun(it.run).catch(() => null)));
  if (token !== S.token) return;
  items.forEach((it, k) => { it.data = runs[k]; it.p = runs[k] && runs[k].parts[it.part]; });
  view.ready();
  closer.ready();
}

function cmpVerdict(items, rep, focus) {
  const lines = [];
  const say = (sev, text, onclick) => lines.push(h('li', { class: `v-line ${sev}${onclick ? ' click' : ''}`, onclick }, sevIcon(sev), h('span', {}, text)));
  if (items.length < 2) {
    say('warn', 'Turn on at least two runs above to compare them.');
  } else {
    // Different code sends the auton to different places - say so before anyone chases a difference that's just that
    const builds = new Map();
    for (const it of items) if (it.build) builds.set(it.build.id, [...(builds.get(it.build.id) || []), it]);
    if (builds.size > 1) {
      const vers = [...builds.values()].map((its) => `${joinList(its.map((it) => it.label))} built ${fmtBuild(its[0].build)}`);
      say('warn', `These runs ran ${builds.size} different versions of the code (${vers.join('; ')}), so some differences may just be the code change.`);
    }
    const r = rep.first;
    if (r) {
      const off = `${r.apart.toFixed(1)} in${r.deg > LIMITS.spreadDeg ? ` and ${r.deg.toFixed(0)}°` : ''}`;
      const zoom = () => focus(r.t0, r.t1);
      if (r.odd !== null) {
        say('warn', `${items[r.odd].label} went its own way at ${stepRef(r.n, r.name)}: it ended ${r.oddD.toFixed(1)} in from where the other runs did.  Until then every run matches - open ${items[r.odd].label} to see what happened in that step.`, zoom);
      } else {
        say('warn', `The runs match until ${stepRef(r.n, r.name)}, which ends up to ${off} apart.  That is the step to work on: it doesn't end in the same place every time, so every step after it starts somewhere different.`, zoom);
      }
      // What the robot measured in that step, run by run, against the other runs
      const measured = items.filter((it) => it.short.steps[r.i] && it.short.steps[r.i].m);
      if (measured.length >= 2) {
        const whys = (r.odd !== null ? [items[r.odd]] : measured).map((it) => ({
          it, cs: offCauses(r.i, it.short, measured.filter((o) => o !== it).map((o) => o.short)),
        }));
        const named = whys.filter((w) => w.cs.length);
        const step = `step ${r.n}`;
        if (r.odd !== null) {
          const w = whys[0];
          say(w.cs.length ? 'warn' : 'good', w.cs.length
            ? `Why ${w.it.label} is different at ${step}: ${joinList(w.cs.slice(0, 3).map((c) => c.brief))}.`
            : `Nothing ${w.it.label} measured stands out at ${step} - no hit or slide, no short stop or reset.  So it most likely started somewhere slightly different, or its wheels spun.`, zoom);
        } else if (named.length) {
          const quiet = whys.length - named.length;
          say('warn', `Why they differ at ${step}: ${named.map((w) => `${w.it.label}: ${joinList(w.cs.slice(0, 2).map((c) => c.brief))}`).join('; ')}${quiet ? `; ${quiet === 1 ? 'the other run' : `the other ${quiet} runs`}: nothing unusual` : ''}.`, zoom);
        } else {
          say('good', `None of the runs measured anything unusual at ${step} - no hit or slide, no short stop or reset.  So it is something odometry can't see: where the robot was placed at the start, or each move settling a little differently inside its exit range.`, zoom);
        }
      }
    } else {
      say('good', `Every run ends every step in the same spot, within ${LIMITS.spreadIn} in and ${LIMITS.spreadDeg}°.`);
    }
    const varied = rep.rows.reduce((m, x) => (!m || x.tSpread > m.tSpread ? x : m), null);
    const total = `The whole auton took ${fmtTime(Math.min(...rep.durs))} to ${fmtTime(Math.max(...rep.durs))}.`;
    if (varied && varied.tSpread > LIMITS.spreadS) {
      say('warn', `${stepRef(varied.n, varied.name).replace(/^s/, 'S')} takes a different time each run: ${fmtTime(Math.min(...varied.ds))} to ${fmtTime(Math.max(...varied.ds))}.  ${total}`, () => focus(varied.t0, varied.t1));
    } else {
      say('good', `Timing is steady - no step varies by more than ${LIMITS.spreadS} s.  ${total}`);
    }
    const sc = items.map((it) => it.short.scores);
    if (Math.min(...sc) !== Math.max(...sc)) say('warn', `It didn't score the same every time: ${items.map((it) => `${it.label} got ${it.short.scores}`).join(', ')}.`);
  }
  for (const it of items) {
    const f = groupAlerts(it.alertMsgs.map((msg) => ({ msg })));
    if (f.length) say(f.some((x) => x.sev === 'bad') ? 'bad' : 'warn', `${it.label}: ${f.map((x) => x.title).join('; ')}.  Click to open it.`, () => showRun(it.run, it.part));
  }
  return h('section', { class: 'panel findings' },
    h('h2', { class: 'panel-title' }, `What's different between these ${plural(items.length, 'run')}`),
    h('ul', { class: 'v-list' }, lines));
}

function cmpSteps(items, rep, focus, view) {
  const maxD = Math.max(0.1, ...rep.rows.flatMap((r) => r.ds));
  return h('section', { class: 'panel' },
    h('h2', { class: 'panel-title' }, 'Step by step'),
    h('p', { class: 'panel-sub' }, 'Each dot is one run (colors match the runs above).  Time spread is fastest to slowest; ended apart is how far apart the two furthest runs ended that step.  Hover a step to put every robot there on the field; click it for the charts.'),
    h('div', { class: 'scroll-x' }, h('table', { class: 'grid steps' },
      h('tr', {}, h('th', {}, ''), h('th', {}, 'Step'), h('th', {}, 'How long it took, each run'), h('th', {}, 'Time spread'), h('th', {}, 'Ended apart')),
      rep.rows.map((r) => {
        const slowish = r.tSpread > LIMITS.spreadS;
        return h('tr', {
          class: `click${(r.split && r.grew) || slowish ? ' warn' : ''}`, title: 'Click to see this step in the charts',
          onclick: () => focus(r.t0, r.t1), onmouseenter: () => view.step(r), onmouseleave: () => view.unstep(),
        },
        h('td', { class: 'n' }, String(r.n)),
        h('td', { class: 'wrap' }, r.name),
        h('td', {}, h('span', { class: 'dots' }, items.map((it, k) => h('span', {
          class: 'dot-run', style: `left:${(r.ds[k] / maxD) * 100}%;background:${it.color}`, title: `${it.label}: ${fmtTime(r.ds[k])}`,
        })))),
        h('td', { class: slowish ? 'warn-text' : 'muted' }, slowish ? sevIcon('warn') : null, `${r.tSpread.toFixed(1)} s`),
        h('td', { class: r.split && r.grew ? 'warn-text' : 'muted', title: r.split && !r.grew ? 'Apart because of an earlier step' : null }, r.split && r.grew ? sevIcon('warn') : null,
          `${r.apart.toFixed(1)} in${r.deg > LIMITS.spreadDeg ? `, ${r.deg.toFixed(0)}°` : ''}`));
      }))));
}

function cmpField(items, host) {
  const panelEl = h('section', { class: 'panel' }, h('h3', {}, 'Where each run went'));
  const field = new FieldMap(panelEl);
  S.fields.push(field);
  const readoutEl = h('div', { class: 'readout' });
  panelEl.append(h('div', { class: 'field-key' }, items.map((it) => h('span', {}, h('i', { class: 'k-sw', style: `background:${it.color}` }), it.label))), readoutEl);
  host.append(panelEl);
  const rest = 'Each box is where that run ended.  Hover a step or a chart to move them.';
  const say = (html) => { readoutEl.innerHTML = html; };
  const ended = () => items.map((it) => ({ x: it.short.end[0], y: it.short.end[1], theta: it.short.end[2], color: it.color }));
  let loaded = false;
  field.set({
    // step numbers on the newest run only, so they don't pile up
    points: items.flatMap((it, k) => it.short.steps.map((st, j) => ({ x: st.x, y: st.y, kind: 'step', label: k === items.length - 1 ? String(j + 1) : null, color: it.color }))),
    robots: ended(),
  });
  const pts = items.flatMap((it) => [...it.short.steps.map((st) => [st.x, st.y]), it.short.end]);
  field.set({ view: fitView(pts.map((q) => q[0]), pts.map((q) => q[1])) });
  say('Loading paths…');
  return {
    ready() {
      loaded = true;
      field.set({
        paths: items.filter((it) => it.p && it.data.cols.x).map((it) => ({ xs: it.data.cols.x, ys: it.data.cols.y, i0: it.p.s0, i1: it.p.s1, color: it.color, width: 2 })),
      });
      say(rest);
    },
    cursor(x) {
      if (x === null) { field.set({ robots: ended() }); say(rest); return; }
      const list = [];
      for (const it of items) {
        if (!it.p || !it.data.cols.x) continue;
        const rel = relTimes(it.data, it.p);
        if (!rel.length) continue;
        const i = it.p.s0 + nearestIndex(rel, Math.min(x, rel[rel.length - 1]));
        list.push({ x: it.data.cols.x[i], y: it.data.cols.y[i], theta: it.data.cols.theta ? it.data.cols.theta[i] : 0, color: it.color });
      }
      field.set({ robots: list });
      say(`<b>${fmtTime(x)}</b> into each auton`);
    },
    step(r) {
      field.set({ robots: r.per.map((e, k) => ({ x: e.x, y: e.y, theta: e.theta, color: items[k].color })) });
      say(`Where each run was at the end of <b>${esc(stepRef(r.n, r.name))}</b>.`);
    },
    unstep() { field.set({ robots: ended() }); say(loaded ? rest : 'Loading paths…'); },
  };
}

function cmpCloser(items, view) {
  let body = null, ready = false, pending = null;
  const build = (range) => {
    if (!body) return;
    if (!ready) { pending = range || [null]; body.innerHTML = '<div class="loading">Loading…</div>'; return; }
    if (S.group) S.group.destroy();
    S.group = null;
    body.innerHTML = '';
    const got = items.filter((it) => it.p);
    const avail = Object.keys(COLS).filter((k) => got.some((it) => it.data.cols[k]));
    const rebuild = () => build(S.group ? [S.group.x0, S.group.x1] : null);
    body.append(
      h('div', { class: 'toolbar' }, h('span', { class: 'tb-label' }, 'Show'), avail.map((k) => h('button', {
        type: 'button', class: 'toggle', 'aria-pressed': String(S.cmp.cols.includes(k)),
        onclick: () => {
          S.cmp.cols = S.cmp.cols.includes(k) ? S.cmp.cols.filter((x) => x !== k) : [...S.cmp.cols, k];
          store.set('cmpCols', S.cmp.cols);
          rebuild();
        },
      }, COLS[k].name))),
      h('div', { class: 'toolbar' }, toolbarSpikes(rebuild),
        h('button', { type: 'button', class: 'ghost', onclick: () => S.group && S.group.reset() }, 'Zoom out'),
        h('span', { class: 'hint' }, 'Time is seconds since each auton started.  Drag across a chart to zoom in · double-click or Esc to zoom out')));
    const chartsEl = h('div');
    body.append(chartsEl);
    const g = S.group = new TimeGroup();
    g.setFull(0, Math.max(1, ...got.map((it) => it.p.dur)));
    const markers = got.flatMap((it) => it.p.alerts.map((e) => ({ x: e.t - it.p.t0, kind: 'alert', msg: `${it.label}: ${explain(e.msg).title}` })));
    for (const k of avail) {
      if (!S.cmp.cols.includes(k)) continue;
      const lines = got.filter((it) => it.data.cols[k]).map((it) => ({
        key: k, label: it.label, color: it.color, xs: relTimes(it.data, it.p),
        ys: it.data.cols[k].subarray(it.p.s0, it.p.s1), scale: COLS[k].scale, item: it,
      }));
      const chart = g.add(new TimeChart(chartsEl, { title: COLS[k].name, unit: COLS[k].unit, lines, markers }));
      if (S.spikes.on && !COLS[k].target && !COLS[k].calm) {
        chart.spikes = lines.flatMap((line) => spikesFor(line.item.data, k, line.xs, line.ys, `part${line.item.p.i}`).map((s) => ({
          x: line.xs[s.i], y: s.value * (line.scale || 1), color: line.color,
          msg: `${line.label}: ${fmtVal(s.value * (line.scale || 1))} ${COLS[k].unit} - usually about ${fmtVal(s.typical * (line.scale || 1))}`,
        })));
        chart.draw();
      }
    }
    if (!g.charts.length) chartsEl.append(h('div', { class: 'empty-state' }, 'Pick what to chart above.'));
    g.on('cursor', (x) => view.cursor(x));
    if (range && range[0] !== null) g.setRange(range[0], range[1]); else g.reset();
  };
  const fold = foldout('Look closer', 'every run\'s charts on top of each other', (el) => { body = el; build(null); });
  return {
    el: fold.el,
    ready() { ready = true; if (pending) { const r = pending; pending = null; build(r); } },
    focus(t0, t1) {
      const fresh = !fold.isBuilt();
      fold.el.open = true;
      fold.ensure();
      const range = [t0 - 0.4, t1 + 0.4];
      if (!ready) pending = range;
      else if (fresh || !S.group) build(range);
      else S.group.setRange(range[0], range[1]);
      if (S.group) S.group.setCursor(t0);
      fold.el.scrollIntoView({ behavior: 'smooth', block: 'start' });
    },
  };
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
  if (e.key === 'Escape' && S.group && !M.el && !/INPUT|TEXTAREA|SELECT/.test(document.activeElement.tagName)) S.group.reset();
});

refreshList();
setInterval(refreshList, 4000);
