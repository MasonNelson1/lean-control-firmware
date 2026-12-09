const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const {test} = require('node:test');
const T = require('../tuning-score.js');
const {replay} = require('../tuning-replay.cjs');

// One CSV row. tgt/act = mean wheel RPM, half = (left - right) / 2.
function row(t, {mode = 'LEAN', tgt = 0, act = 0, half = 0, actHalf = half, speed = 0, turn = 0, weight = 650} = {}) {
  return {time_ms: t, F: 100, B: 100, L: 100, R: 100, total: 900, userWeight: weight, speed, turn,
    leftTargetRPM: tgt + half, rightTargetRPM: tgt - half, leftSmoothedRPM: tgt + half, rightSmoothedRPM: tgt - half,
    stopped: 0, leftActualRPM: act + actHalf, rightActualRPM: act - actHalf, leftBoostCurrent: 0, rightBoostCurrent: 0, mode};
}
const CORNER = 'DBG CORNER neutral=-0.30/-1.60 passive=nan/nan dead=-0.55/-0.05/-1.85/-1.35 full=-2.20/1.60/-3.20/0.30 reachCal=0 empty=391/406/427/400 auto=0';
function attempt(rows, lines = []) {
  const s = T.createState();
  T.handleLine(s, CORNER);
  for (const r of rows) T.handleRow(s, r);
  for (const l of lines) T.handleLine(s, l);
  T.handleRow(s, row(rows.at(-1).time_ms + 50, {mode: 'DISARM'}));
  assert.equal(s.attempts.length, 1);
  return s.attempts[0];
}

test('the 19-column row parses, nan targets in DISARM included', () => {
  const r = T.parseRow('990267,138,276,365,194,973,664,0.0000,0.0000,nan,nan,nan,nan,1,-3.0594,-4.9672,0.0000,0.0000,DISARM');
  assert.equal(r.mode, 'DISARM');
  assert.ok(Number.isNaN(r.leftTargetRPM));
  assert.equal(r.rightActualRPM, -4.9672);
  assert.equal(T.parseRow('1,2,3'), null);
  assert.equal(T.parseRow('990267,138,276,365,194,973,664,0,0,0,0,0,0,1,0,0,0,0,FLY'), null);
});

test('DBG CORNER gives the reach the settings hold (full minus neutral)', () => {
  const c = T.parseCorner('DBG CORNER neutral=-0.28/-1.25 passive=nan/nan dead=-0.53/-0.03/-1.50/-1.00 full=-2.18/1.62/-2.84/0.63 reachCal=0 empty=391/406/427/400 auto=0');
  assert.deepEqual(Object.values(c.reach).map(v => Number(v.toFixed(2))), [1.88, 1.59, 1.9, 1.9]);
  assert.equal(T.parseCorner('DBG CORNER neutral=nan/nan passive=nan/nan dead=nan/nan/nan/nan full=nan/nan/nan/nan reachCal=0').neutral, null);
});

test('an attempt is one stretch in LEAN; a DISARM row or a restart ends it', () => {
  const s = T.createState();
  for (let t = 1000; t < 3000; t += 50) T.handleRow(s, row(t));
  assert.ok(T.current(s));
  T.handleRow(s, row(3000, {mode: 'DISARM'}));
  assert.equal(s.attempts.length, 1);
  for (let t = 4000; t < 5000; t += 50) T.handleRow(s, row(t));
  T.handleRow(s, row(100)); // the Teensy clock started over: a power-on
  assert.equal(s.attempts.length, 2);
});

test('a stop that eases off mid-way shows as rebound; a clean one does not', () => {
  const ride = rebound => {
    const rows = [];
    let t = 0, v = 0;
    for (; t < 2000; t += 50) { v = Math.min(80, v + 4); rows.push(row(t, {tgt: 80, act: v})); }
    for (let k = 0; t < 6000; t += 50, k++) {
      v = Math.max(0, v - 3);
      // the ask drops to 0, then (rebound) climbs back while the chair still rolls
      const tgt = k < 4 ? 0 : v > 20 ? rebound : 0;
      rows.push(row(t, {tgt, act: v}));
      if (v === 0 && k > 40) break;
    }
    return attempt(rows);
  };
  const eased = T.score('brake', ride(15));
  assert.equal(eased.headline.label, 'Stop rebound');
  assert.equal(eased.headline.value, 15);
  assert.equal(T.score('brake', ride(0)).headline.value, 0);
});

test('self-brake: the braking shift turns a real forward lean into no command', () => {
  const rows = [];
  for (let t = 0; t < 3000; t += 50) rows.push(row(t, {tgt: 60, act: 60}));
  // y = -0.2 is well past the front edge (-1.35); yc = -1.5 is inside the no-output box.
  const lines = [0, 50, 100].map(dt => `DBG BLC ${1000 + dt} -1.20 1.30 -0.20 -1.50 0.00 -0.30 0.50`);
  const a = attempt(rows, []);
  for (const l of lines) T.handleLine({open: a, attempts: [], corner: a.corner, settingsSeen: []}, l);
  const s = T.score('brake', {...a, rows: [...a.rows, ...[0, 1, 2, 3, 4, 5].map(k => row(3000 + 50 * k, {tgt: 0, act: 60 - 12 * k}))]});
  assert.equal(s.guard.label, 'Self-brake');
  assert.equal(s.guard.value, 1);
  assert.equal(s.guard.ok, false);
});

test('launch sag is the share of the ask lost while the wheels still speed up', () => {
  const rows = [];
  let t = 0;
  for (; t < 1000; t += 50) rows.push(row(t));
  for (let v = 0; t < 2600; t += 50) { v += 4; rows.push(row(t, {tgt: t < 1600 ? 100 : 60, act: v})); }
  const s = T.score('launch', attempt(rows));
  assert.equal(s.found, '1 launches');
  assert.equal(s.headline.value, 40);
});

test('a 180 from a roll: time to 180 and how far the chair moved toward the defender', () => {
  const rows = [];
  let t = 0;
  for (; t < 1000; t += 50) rows.push(row(t, {tgt: 20, act: 20}));
  // asked: hard right; wheels: left +40, right -40 RPM = 1.27 m/s each, 2.7 rad/s about the middle
  for (; t < 3000; t += 50) rows.push(row(t, {tgt: 0, act: 0, half: 40, actHalf: 40}));
  const a = attempt(rows);
  const p = T.findPivots(a.rows, a.slip);
  assert.equal(p.length, 1);
  assert.equal(p[0].dir, 'right');
  assert.ok(p[0].seconds > 1.0 && p[0].seconds < 1.4, String(p[0].seconds));
  assert.ok(Math.abs(p[0].drift) < 5, String(p[0].drift));
  assert.equal(T.score('pivot', a).headline.label, 'Time to 180');
  // A garbled gyro value is not believed.
  const slip = [{t: 1500, yawWheels: 0, gL: 2398544, gR: NaN}];
  assert.equal(T.findPivots(a.rows, slip)[0].dir, 'right');
});

test('held turns: dropouts in a circle at speed', () => {
  const rows = [];
  for (let t = 0; t < 4000; t += 50) {
    const dip = t % 1000 < 150;
    rows.push(row(t, {tgt: 60, act: 60, half: 15, actHalf: 12, turn: dip ? 0.05 : 0.4}));
  }
  const s = T.score('fastturn', attempt(rows));
  assert.equal(s.headline.label, 'Turn dropouts');
  assert.ok(s.headline.value >= 7 && s.headline.value <= 11, String(s.headline.value));
});

test('a reach calibration that leaves the reach unchanged is reported as rejected', () => {
  const rows = [];
  for (let t = 0; t < 8000; t += 50) rows.push(row(t));
  const a = attempt(rows, ['DBG EVT 1000 cal-hold-start held_ms=1000 rpmL=0.0 rpmR=0.0', 'DBG EVT 7000 cal-end disarm']);
  const s = T.score('reach', a);
  assert.equal(s.guard.value, 'rejected');
  assert.match(s.advice, /rejected/);
});

test('every step names its settings, and none is 110 or 111', () => {
  for (const s of T.steps) {
    assert.ok(s.settings.length && s.maneuver && s.notice && s.better, s.key);
    for (const id of s.settings) assert.ok(!T.neverSend.has(id) && T.riderSettings.includes(id), `${s.key} ${id}`);
    assert.equal(typeof T.score(s.key, null).advice, 'string');
  }
  assert.ok(!T.riderSettings.includes(111) && !T.riderSettings.includes(110));
});

test('docs/TUNING-ROUTINE.md walks the same steps with the same settings', () => {
  const doc = fs.readFileSync(path.join(__dirname, '..', '..', 'docs', 'TUNING-ROUTINE.md'), 'utf8');
  T.steps.forEach((s, i) => {
    const heading = new RegExp(`^### ${i + 1}\\. ${s.title.replace(/[()]/g, '\\$&')}`, 'm');
    assert.match(doc, heading, s.title);
    const named = s.settings.length > 1 ? `${s.settings[0]}–${s.settings.at(-1)}` : `(${s.settings[0]})`;
    assert.ok(doc.includes(named), `${s.title}: ${named}`);
  });
});

// The 12/08 session (not in git): only where the log is on this laptop.
const LOG = 'C:/Users/CharlesFriley/Projects/LEAN-Codebase/wheelchair-firmware/logs/live/2026-12-08-183556.csv';
test('real log 2026-12-08: rider C\'s rejected reach calibration and rider A\'s stops are found', {skip: !fs.existsSync(LOG) && 'the 12/08 tap log is not on this machine'}, async () => {
  // The capture may still be writing this log: only 18:35-19:40 counts.
  const found = [];
  await replay(LOG, (a, host) => { const h = host.get(a) || ''; if (h >= '18:35' && h < '19:40') found.push(a); });
  // Rider C (19:31-19:38) never got a reach calibration through: the back lean stayed under 0.1 in.
  const rejected = found.filter(a => T.score('reach', a).guard?.value === 'rejected');
  assert.equal(rejected.length, 4);
  const riderA = found.find(a => T.summary(a).seconds > 380 && T.summary(a).weight === 655); // 19:02-19:09, 404 s
  const brake = T.score('brake', riderA, {settings: {97: 0.2}});
  assert.ok(brake.headline.value > 10 && brake.headline.value < 60, String(brake.headline.value));
  assert.equal(brake.guard.label, 'Self-brake');
});
