#!/usr/bin/env node
'use strict';
// Runs a tap log through the rider tuning routine's scoring (tuning-score.js),
// the same code the dashboard's Rider tuning page uses. One block per stretch
// in LEAN, with every step that found its maneuver in it.
//
//   node debugViewer/tuning-replay.cjs logs/live/2026-12-08-183556.csv
//   node debugViewer/tuning-replay.cjs <log> --step brake --set 97=0.2 --min 20
//
// --set id=value   the setting values the stretch was ridden with (the log does not
//                  carry them); defaults otherwise. 30=0.5,0.25 for a curve.
// --min seconds    skip stretches shorter than this (default 10)
// --json           machine-readable
const fs = require('node:fs');
const path = require('node:path');
const readline = require('node:readline');
const TuningScore = require(path.join(__dirname, 'tuning-score.js'));

function parseArgs(argv) {
  const args = {files: [], steps: null, settings: {}, min: 10, json: false};
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    if (a === '--step') (args.steps ||= []).push(argv[++i]);
    else if (a === '--set') {
      const [id, value] = argv[++i].split('=');
      args.settings[Number(id)] = value.includes(',') ? value.split(',').map(Number) : Number(value);
    } else if (a === '--min') args.min = Number(argv[++i]);
    else if (a === '--json') args.json = true;
    else args.files.push(a);
  }
  return args;
}

// A tap log line is "host_time,<line from the chair>".
async function replay(file, onAttempt) {
  const state = TuningScore.createState();
  const hostAt = new Map();
  let seen = 0;
  const stream = fs.createReadStream(file, {encoding: 'utf8'});
  const lines = readline.createInterface({input: stream, crlfDelay: Infinity});
  // An attempt is scored once it has settled: a reach calibration's new reach
  // arrives in DBG CORNER up to a second after it ends.
  const flush = (all = false) => {
    while (seen < state.attempts.length && (all || TuningScore.settled(state, state.attempts[seen]))) onAttempt(state.attempts[seen++], hostAt);
    if (seen > 25) { state.attempts.splice(0, seen); seen = 0; }
  };
  for await (const raw of lines) {
    const comma = raw.indexOf(',');
    if (comma < 0) continue;
    const host = raw.slice(0, comma), line = raw.slice(comma + 1);
    const before = state.open;
    TuningScore.feed(state, line);
    if (state.open && state.open !== before) hostAt.set(state.open, host);
    flush();
  }
  if (state.open) state.attempts.push(Object.assign(state.open, {cornerAfter: state.corner}));
  flush(true);
}

async function main() {
  const args = parseArgs(process.argv.slice(2));
  if (!args.files.length) {
    console.error('usage: node tuning-replay.cjs <tap log.csv> [--step key] [--set id=value] [--min s] [--json]');
    console.error('steps: ' + TuningScore.steps.map(s => s.key).join(' '));
    process.exit(2);
  }
  const keys = args.steps || TuningScore.steps.map(s => s.key);
  const out = [];
  for (const file of args.files) {
    await replay(file, (attempt, hostAt) => {
      const sum = TuningScore.summary(attempt);
      if (sum.seconds < args.min) return;
      const scores = {};
      for (const key of keys) {
        const s = TuningScore.score(key, attempt, {settings: args.settings});
        if (s.headline) scores[key] = s;
      }
      const item = {file: path.basename(file), host: hostAt.get(attempt) || null, ...sum,
        reach: attempt.cornerAfter?.reach || attempt.corner?.reach || null, scores};
      out.push(item);
      if (args.json) return;
      const reach = item.reach ? ['forward', 'back', 'left', 'right'].map(k => item.reach[k].toFixed(2)).join('/') : '—';
      console.log(`\n== ${item.file} ${item.host || ''}  t=${(sum.start / 1000).toFixed(0)} s  ${sum.seconds.toFixed(0)} s in LEAN  weight ${sum.weight}  top ${sum.maxSpeed.toFixed(1)} m/s  reach F/B/L/R ${reach}`);
      for (const [key, s] of Object.entries(scores)) {
        const h = s.headline;
        const guard = s.guard ? `  | ${s.guard.label}: ${s.guard.value ?? '—'}${s.guard.ok ? '' : ' !!'}` : '';
        console.log(`   ${key.padEnd(10)} ${h.label}: ${h.value} ${h.unit}${guard}   [${s.found}]`);
        for (const [label, text] of s.details) console.log(`   ${''.padEnd(10)}   ${label}: ${text}`);
      }
    });
  }
  if (args.json) console.log(JSON.stringify(out, null, 1));
}

if (require.main === module) main().catch(error => { console.error(error); process.exit(1); });
module.exports = {replay, parseArgs};
