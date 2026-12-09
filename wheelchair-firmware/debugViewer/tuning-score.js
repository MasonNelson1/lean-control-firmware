'use strict';

/**
 * Rider tuning routine: the steps, and the score of each attempt, computed from
 * the telemetry the dashboard already receives (the 20 Hz CSV row and the
 * DBG BLC / COP / CORNER / SLIP / EVT / BOOT lines). Pure: no DOM, no link.
 * tuning.js drives the page; tools/tuning-replay.cjs runs a tap log through it.
 * The routine itself, for people: docs/TUNING-ROUTINE.md.
 *
 * Definitions follow tools/brake_report.py and tools/lowspeed_report.py where
 * those have one (stop start, launch from rest, held segment, lag); what is new
 * here is said where it is defined. About 30% of Bluetooth lines are lost, so
 * nothing below assumes consecutive samples: every rate uses the real time step
 * and skips gaps over MAX_GAP_MS.
 */
const TuningScore = (() => {
  // src/config/DriveSettings.cpp wheel circumference 1.89865 m: wheel RPM per m/s.
  const RPM_PER_MS = 60 / 1.89865;
  // MAX_SPEED 4.917 m/s in wheel RPM: a lean command of 1.0 (docs/CONTROL-SYSTEM.md §10).
  const FULL_RPM = 4.91744 * RPM_PER_MS;
  // brakecomp::TrackWidthEstimateM (measured with a tape on 2026-12-05).
  const TRACK_M = 0.94;
  const MAX_GAP_MS = 300;
  const ATTEMPT_GAP_MS = 3000; // no LEAN row for this long ends an attempt
  const MAX_ATTEMPT_MS = 20 * 60 * 1000;
  const KEEP_ATTEMPTS = 30;

  // ---- the routine -------------------------------------------------------
  // One setting per step (reach is four numbers set together). `keep`: where
  // the value lives across a power-on on build 8512b7dc (see the doc).
  const steps = [
    {key: 'still', title: 'Sit still', settings: [91], keep: 'saved',
      maneuver: 'CAL press (1 s hold, sitting upright and engaged). Then sit still in LEAN for 10 s, hands off the wheels, and press DISARM.',
      notice: 'The chair must not creep or twitch while the rider sits still.',
      better: 'Stray command 0%. Wobble (95th percentile) under the deadzone.'},
    {key: 'reach', title: 'Lean to each limit (reach)', settings: [92, 93, 94, 95], keep: 'saved after Pin',
      maneuver: 'Reach calibration: hold CAL past 4 s (CAL LED blinks fast), lean as far as comfortable forward, back, left, right, release. It ends in DISARM. Do it twice.',
      notice: 'The two calibrations should give about the same reach. Pin the one the rider wants; a reach calibration is NOT kept after power-off unless it is pinned.',
      better: 'Spread between the two calibrations under 0.3 in. Peak lean at least 1.2x the reach (headroom).'},
    {key: 'creep', title: 'Creep: walking pace and slower', settings: [30], keep: 'saved',
      maneuver: 'Three times: walking pace forward for 3 s, then stop. Then roll 2 m as slowly as possible.',
      notice: 'Rider: can they hold a slow, even speed? Observer: does the chair surge or stall?',
      better: 'Creep ripple lower. Walking pace should need about a third to a half of the forward reach.'},
    {key: 'launch', title: 'Launch straight', settings: [123], keep: 'saved (tuning store)',
      maneuver: 'Three launches from standstill to jogging speed, straight: lean and HOLD the lean for 2 s, then hold the speed for 3 s. Slow down gently, no hard stops.',
      notice: 'Rider: does the chair surge then sag (too little)? Does it keep pulling after they sit back (too much)?',
      better: 'Launch sag (share of the ask lost while the chair speeds up) lower. Self-push must stay 0.'},
    {key: 'brake', title: 'Launch and stop in a straight line', settings: [97], keep: 'saved',
      maneuver: 'Three times: launch to half speed or more, then lean back to stop, straight.',
      notice: 'Rider: does the brake ease off mid-stop (too little)? Does the chair brake by itself on small slowdowns (too much)?',
      better: 'Stop rebound lower. Self-brake must stay 0.'},
    {key: 'cruise', title: 'Steady cruise', settings: [70], keep: 'saved',
      maneuver: 'Twice: cruise straight at a steady speed for 5 s, ease a little faster, then a little slower.',
      notice: 'Rider: does the chair rock back and forth with them? Does it feel late?',
      better: 'Forward rocking lower without the lag climbing past about 400 ms.'},
    {key: 'slowturn', title: 'Slow turn each way', settings: [31], keep: 'saved',
      maneuver: 'A walking-pace circle to the left, then one to the right, about 3 s each.',
      notice: 'Rider: can they hold an even, slow turn? Do left and right feel the same?',
      better: 'Turn steadiness (variation) lower; left and right turn rates within 20%.'},
    {key: 'fastturn', title: 'Circle at speed each way', settings: [125], keep: 'saved (tuning store)',
      maneuver: 'Circle at speed (1.5 m/s or more) for 5 s to the left, then to the right.',
      notice: 'Rider: is it a smooth circle, or a polygon that keeps letting go of the turn? Can they still end the turn by sitting up?',
      better: 'Turn dropouts lower, and the rider can still end the turn by sitting up.'},
    {key: 'sturn', title: 'S-turns at speed', settings: [121], keep: 'saved (tuning store)',
      maneuver: 'S-turns (slalom) at speed: five swings or more.',
      notice: 'Rider: does the turn arrive late, or is it jerky?',
      better: 'Turn lag lower without the turn slew climbing (jerky). Setting 120 (turn response time) uses the same S-turns if needed.'},
    {key: 'pivot', title: '180 each way from a roll', settings: [128], keep: 'saved (tuning store)',
      maneuver: 'Roll at walking pace, then turn 180 to the left. Again to the right. Twice each.',
      notice: 'Rider: fast enough to beat a defender? Observer: does it snap in?',
      better: 'Time to 180 lower, as long as the rider stays in control.'},
    {key: 'pivotdrift', title: '180s: drift toward the defender', settings: [130], keep: 'saved (tuning store)',
      maneuver: 'Same as the step before: 180 each way from a roll, twice each.',
      notice: 'Observer: how far does the chair travel forward while it turns (into a defender)?',
      better: 'Forward drift during the 180 lower, as long as the time to 180 does not climb.'}
  ];
  // Every setting the routine records in a rider file. Never 110 (bench test)
  // or 111 (battery regen limit: 7.5 A per side, not part of tuning).
  const riderSettings = [91, 92, 93, 94, 95, 30, 123, 97, 70, 31, 125, 121, 120, 128, 130];
  const neverSend = new Set([110, 111]);

  // ---- parsing ------------------------------------------------------------
  const csvFields = 'time_ms F B L R total userWeight speed turn leftTargetRPM rightTargetRPM leftSmoothedRPM rightSmoothedRPM stopped leftActualRPM rightActualRPM leftBoostCurrent rightBoostCurrent'.split(' ');
  // The 19-column row with mode (bluetooth.js parseBluetoothLine has the full rules;
  // this is for replay and tests, the page hands over rows it already parsed).
  function parseRow(line) {
    const parts = line.split(',');
    if (parts.length !== 19) return null;
    const mode = parts[18].trim();
    if (!['LEAN', 'REMOTE', 'DISARM', 'ASSIST'].includes(mode)) return null;
    const row = {mode};
    for (let i = 0; i < 18; i++) {
      const text = parts[i].trim();
      // Like bluetooth.js: calculated fields may be nan (DISARM sends nan targets).
      if (i >= 7 && i !== 13 && /^[+-]?(nan|inf)/i.test(text)) { row[csvFields[i]] = NaN; continue; }
      const v = Number(text);
      if (text === '' || !Number.isFinite(v)) return null;
      row[csvFields[i]] = v;
    }
    return row;
  }
  const num = s => { const v = Number(s); return Number.isFinite(v) ? v : null; };
  function numbers(line, prefix) {
    if (!line.startsWith(prefix)) return null;
    return line.slice(prefix.length).trim().split(/\s+/).map(num);
  }
  function parseCorner(line) {
    if (!line.startsWith('DBG CORNER ')) return null;
    const pair = key => {
      const m = new RegExp(`\\b${key}=([^\\s]+)`).exec(line);
      return m ? m[1].split('/').map(num) : null;
    };
    const neutral = pair('neutral'), dead = pair('dead'), full = pair('full'), cal = pair('reachCal');
    if (!neutral || !dead || !full || neutral.length !== 2 || dead.length !== 4 || full.length !== 4) return null;
    if ([...neutral, ...dead, ...full].some(v => v === null)) return {neutral: null};
    const [nx, ny] = neutral, [fL, fR, fB, fF] = full;
    return {
      neutral: {x: nx, y: ny},
      dead: {left: dead[0], right: dead[1], back: dead[2], front: dead[3]},
      reach: {forward: fF - ny, back: ny - fB, left: nx - fL, right: fR - nx},
      reachCal: cal ? cal[0] === 1 : false
    };
  }

  // ---- state --------------------------------------------------------------
  function createState() {
    return {corner: null, boot: null, open: null, attempts: [], lastT: null, lastWeight: null, settingsSeen: []};
  }
  function newAttempt(state, t) {
    return {start: t, end: t, rows: [], blc: [], cop: [], slip: [], events: [], corner: state.corner, cornerAfter: null};
  }
  function closeAttempt(state) {
    const a = state.open;
    state.open = null;
    if (!a || !a.rows.length) return;
    a.cornerAfter = state.corner;
    state.attempts.push(a);
    if (state.attempts.length > KEEP_ATTEMPTS) state.attempts.shift();
  }
  // The Teensy clock restarted (a power-on): nothing before it lines up.
  // Only telemetry rows move this clock: a DBG line the radio ran together
  // with another can carry a garbage time.
  function timeCheck(state, t) {
    if (state.lastT !== null && t < state.lastT - 1000) {
      closeAttempt(state);
      state.corner = null;
    }
    state.lastT = t;
  }
  function handleRow(state, row) {
    const t = row.time_ms;
    if (!Number.isFinite(t)) return;
    timeCheck(state, t);
    if (Number.isFinite(row.userWeight)) state.lastWeight = row.userWeight;
    if (row.mode === 'LEAN') {
      if (state.open && (t - state.open.end > ATTEMPT_GAP_MS || t - state.open.start > MAX_ATTEMPT_MS)) closeAttempt(state);
      if (!state.open) state.open = newAttempt(state, t);
      state.open.rows.push(row);
      state.open.end = t;
    } else if (state.open) {
      closeAttempt(state);
    }
  }
  // Lines are kept only while an attempt is open, except the 1 Hz status the
  // next attempt needs (CORNER) and events: a reach calibration ends in DISARM.
  function handleLine(state, line) {
    line = line.trim();
    if (line.startsWith('DBG CORNER ')) {
      const c = parseCorner(line);
      if (c) {
        state.corner = c.neutral ? c : null;
        if (state.open && c.neutral && !state.open.corner) state.open.corner = c;
        // A reach calibration ends in DISARM and the new reach shows up to a
        // second later: give it to the attempt that just ended.
        const last = state.attempts.at(-1);
        if (!state.open && c.neutral && last && state.lastT - last.end < 5000) last.cornerAfter = c;
      }
      return true;
    }
    if (line.startsWith('DBG BOOT ')) {
      const m = /stamp=([0-9a-f]{8})/.exec(line);
      if (m) state.boot = m[1];
      return true;
    }
    let v;
    if ((v = numbers(line, 'DBG BLC ')) && v.length >= 5 && v[0] !== null) {
      const [t, a, shift, y, yc, alat = null, x = null, level = null] = v;
      if (state.open && t >= state.open.start - 100) state.open.blc.push({t, a, shift, y, yc, alat, x, level});
      return true;
    }
    if ((v = numbers(line, 'DBG COP ')) && v.length >= 5 && v[0] !== null) {
      const [t, x, y, dx, dy] = v;
      if (state.open && t >= state.open.start - 100) state.open.cop.push({t, x, y, dx, dy});
      return true;
    }
    if ((v = numbers(line, 'DBG SLIP ')) && v.length >= 4 && v[0] !== null) {
      const [t, yawWheels, gL, gR] = v;
      if (state.open && t >= state.open.start - 100) state.open.slip.push({t, yawWheels, gL, gR});
      return true;
    }
    const e = /^DBG EVT (\d+) (\S+)\s*(.*)$/.exec(line);
    if (e) {
      const t = Number(e[1]);
      const event = {t, kind: e[2], detail: e[3]};
      if (state.open) state.open.events.push(event);
      else if (state.attempts.length && t - state.attempts.at(-1).end < 15000) state.attempts.at(-1).events.push(event);
      if (/^(settings-saved|tuning-saved|settings|tuning-loaded|reach-calibrated)$/.test(event.kind)) {
        state.settingsSeen.push(event);
        if (state.settingsSeen.length > 50) state.settingsSeen.shift();
      }
      return true;
    }
    return false;
  }
  // Line or CSV row, for replay.
  function feed(state, line) {
    const row = parseRow(line);
    if (row) handleRow(state, row);
    else handleLine(state, line);
  }
  // A closed attempt is final once a newer one has started, the chair restarted,
  // or 5 s of telemetry have passed since it ended (the DBG CORNER after a
  // reach calibration comes up to a second late).
  function settled(state, attempt) {
    const i = state.attempts.indexOf(attempt);
    return i < 0 || i < state.attempts.length - 1 || Boolean(state.open) || state.lastT === null || state.lastT < attempt.end || state.lastT - attempt.end >= 5000;
  }
  // The attempt in progress, as if it ended now (the page shows it live).
  function current(state) {
    if (!state.open) return null;
    return {...state.open, cornerAfter: state.corner, live: true};
  }

  // ---- signal helpers ---------------------------------------------------------
  const meanRpm = r => (r.leftActualRPM + r.rightActualRPM) / 2;
  const targetRpm = r => (r.leftTargetRPM + r.rightTargetRPM) / 2;
  const halfTarget = r => (r.leftTargetRPM - r.rightTargetRPM) / 2; // + = turning right
  const halfActual = r => (r.leftActualRPM - r.rightActualRPM) / 2;
  const speedMS = r => meanRpm(r) / RPM_PER_MS;
  // Yaw, rad/s, + = turning left (the firmware's convention).
  const wheelYaw = r => (r.rightActualRPM - r.leftActualRPM) / RPM_PER_MS / TRACK_M;
  const finite = (...xs) => xs.every(Number.isFinite);
  const validRow = r => finite(r.leftActualRPM, r.rightActualRPM, r.leftTargetRPM, r.rightTargetRPM);

  function quantile(xs, q) {
    const s = xs.filter(Number.isFinite).sort((a, b) => a - b);
    if (!s.length) return null;
    const at = (s.length - 1) * q, lo = Math.floor(at), hi = Math.ceil(at);
    return s[lo] + (s[hi] - s[lo]) * (at - lo);
  }
  const median = xs => quantile(xs, 0.5);
  const mean = xs => xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : null;
  function sd(xs) {
    if (xs.length < 2) return null;
    const m = mean(xs);
    return Math.sqrt(xs.reduce((a, x) => a + (x - m) ** 2, 0) / (xs.length - 1));
  }
  // Split rows into runs with no gap over MAX_GAP_MS that all pass `keep`.
  function runs(rows, keep, gap = MAX_GAP_MS) {
    const out = [];
    let cur = [];
    for (const r of rows) {
      if (keep(r) && (!cur.length || r.time_ms - cur.at(-1).time_ms <= gap)) cur.push(r);
      else {
        if (cur.length) out.push(cur);
        cur = keep(r) ? [r] : [];
      }
    }
    if (cur.length) out.push(cur);
    return out;
  }
  // Moving average of f over +-halfMs (by time, so missing rows do not bias it).
  function movingAverage(rows, f, halfMs) {
    const out = [];
    let lo = 0, hi = 0, sum = 0, n = 0;
    for (let i = 0; i < rows.length; i++) {
      const t = rows[i].time_ms;
      while (hi < rows.length && rows[hi].time_ms <= t + halfMs) { sum += f(rows[hi]); n++; hi++; }
      while (rows[lo].time_ms < t - halfMs) { sum -= f(rows[lo]); n--; lo++; }
      out.push(sum / n);
    }
    return out;
  }
  // Delay (ms) that best lines `follow` up with `lead` over runs of rows:
  // lowspeed_report.py's lag, on a 50 ms grid by linear interpolation.
  function bestLag(segments, lead, follow, maxMs = 800, minSpan = 0.5) {
    let best = null;
    const grids = segments.filter(s => s.length >= 10).map(s => {
      const t0 = s[0].time_ms, t1 = s.at(-1).time_ms;
      const at = (f, t) => {
        let j = 1;
        while (j < s.length && s[j].time_ms < t) j++;
        if (j >= s.length) return f(s.at(-1));
        const a = s[j - 1], b = s[j], w = b.time_ms === a.time_ms ? 0 : (t - a.time_ms) / (b.time_ms - a.time_ms);
        return f(a) + (f(b) - f(a)) * w;
      };
      const grid = [];
      for (let t = t0; t <= t1; t += 50) grid.push([at(lead, t), at(follow, t)]);
      return grid;
    });
    const span = Math.max(0, ...grids.flat().map(([a]) => Math.abs(a)));
    if (span < minSpan) return null;
    for (let lag = 0; lag <= maxMs; lag += 50) {
      const k = lag / 50;
      let err = 0, n = 0;
      for (const g of grids) for (let i = 0; i + k < g.length; i++) { err += (g[i + k][1] - g[i][0]) ** 2; n++; }
      if (n >= 20 && (best === null || err / n < best.err)) best = {lag, err: err / n};
    }
    return best ? best.lag : null;
  }
  // Pooled within-group slope of y on x: each maneuver's own mean is taken out,
  // so a lean the rider holds through it (intent) does not count as throw.
  // `se` is the slope's standard error; callers show the estimate only when it
  // is tight (free riding mixes intent into it, see the doc).
  function pooledSlope(groups) {
    let sxy = 0, sxx = 0, n = 0, k = 0;
    const centred = [];
    for (const g of groups) {
      if (g.length < 4) continue;
      const mx = mean(g.map(p => p[0])), my = mean(g.map(p => p[1]));
      k++;
      for (const [x, y] of g) { centred.push([x - mx, y - my]); sxy += (x - mx) * (y - my); sxx += (x - mx) ** 2; n++; }
    }
    if (n < 15 || sxx <= 0) return null;
    const slope = sxy / sxx;
    const rss = centred.reduce((s, [x, y]) => s + (y - slope * x) ** 2, 0);
    const se = n - k - 1 > 0 ? Math.sqrt(rss / (n - k - 1) / sxx) : Infinity;
    return {slope, n, se, groups: k};
  }
  const THROW_SE_MAX = 0.05; // in per m/s²
  const throwText = (est, sign = 1) => !est ? 'not enough samples' :
    est.se > THROW_SE_MAX ? `not measured reliably (${(sign * est.slope).toFixed(2)} ± ${est.se.toFixed(2)})` :
      `${(sign * est.slope).toFixed(2)} ± ${est.se.toFixed(2)} in per m/s² (${est.n} samples, ${est.groups} maneuvers)`;
  // How much speed a measured CoP y asks for (0..1), by the firmware's corner
  // math (lean_layout.cpp axisLean + the response curve): a ramp from the front
  // edge of the no-output box to the forward reach, then the curve's exponent.
  function forwardAsk(y, corner, reachForward, exponent) {
    if (!corner || !Number.isFinite(y)) return null;
    const dz = corner.dead.front - corner.neutral.y;
    const d = y - corner.dead.front;
    if (d <= 0) return 0;
    const span = Math.max(0.1, reachForward - dz);
    return Math.min(1, d / span) ** exponent;
  }
  const curveExponent = knee => Array.isArray(knee) && knee[0] > 0 && knee[0] < 1 && knee[1] > 0 && knee[1] < 1 ? Math.log(knee[1]) / Math.log(knee[0]) : 2;
  // Episodes: runs of flagged samples with no gap over 150 ms, at least two samples.
  function episodes(samples, flagged) {
    let count = 0, run = 0, last = null, ticks = 0;
    for (const p of samples) {
      const f = flagged(p);
      if (f && run && p.t - last <= 150) run++;
      else if (f) run = 1;
      else run = 0;
      if (f) { ticks++; last = p.t; if (run === 2) count++; }
    }
    return {count, ticks};
  }
  const inWindow = (list, t0, t1) => list.filter(p => p.t >= t0 && p.t <= t1);
  const round = (v, d = 2) => v === null || v === undefined || !Number.isFinite(v) ? null : Number(v.toFixed(d));

  // ---- maneuver detection -------------------------------------------------------
  // Stops (brake_report.py, simplified): rolling forward at 1 m/s or more, the
  // asked speed falls under half the wheel speed after being at or above 80% of
  // it in the last 0.5 s. Ends at standstill (both wheels under 3 RPM), a
  // re-lean (asked over wheel speed + 5 RPM), a hole over 400 ms, or 5 s.
  function findStops(rows) {
    const out = [];
    const ok = rows.filter(validRow);
    for (let i = 1; i < ok.length; i++) {
      const r = ok[i], v = meanRpm(r), tg = targetRpm(r);
      if (v < RPM_PER_MS || tg >= 0.5 * v) continue;
      let armed = false;
      for (let j = i - 1; j >= 0 && r.time_ms - ok[j].time_ms <= 500; j--) {
        if (targetRpm(ok[j]) >= 0.8 * meanRpm(ok[j])) { armed = true; break; }
      }
      if (!armed) continue;
      const stop = {start: r.time_ms, v0: v / RPM_PER_MS, rows: [r]};
      let j = i + 1, low = tg, rebound = 0;
      for (; j < ok.length; j++) {
        const s = ok[j], vs = meanRpm(s), ts = targetRpm(s);
        if (s.time_ms - stop.rows.at(-1).time_ms > 400 || s.time_ms - stop.start > 5000) break;
        stop.rows.push(s);
        if (Math.max(Math.abs(s.leftActualRPM), Math.abs(s.rightActualRPM)) < 3) { stop.still = true; break; }
        if (ts > vs + 5) { stop.relean = true; break; }
        low = Math.min(low, ts);
        // A false "go" while the chair is still clearly rolling (0.3 m/s).
        if (vs > 0.3 * RPM_PER_MS) rebound = Math.max(rebound, ts - low);
      }
      stop.end = stop.rows.at(-1).time_ms;
      stop.rebound = rebound;
      stop.vEnd = meanRpm(stop.rows.at(-1)) / RPM_PER_MS;
      stop.done = stop.still || stop.vEnd < 0.25 * stop.v0;
      const dt = (stop.end - stop.start) / 1000;
      stop.decel = dt > 0 ? (stop.v0 - stop.vEnd) / dt : null;
      out.push(stop);
      while (i < ok.length && ok[i].time_ms <= stop.end) i++;
    }
    return out;
  }
  // Launches (lowspeed_report.py starts): both wheels under 3 RPM for 0.3 s,
  // then the asked speed passes 20 RPM forward within 1.5 s.
  const LAUNCH_WINDOW_MS = 1500;
  function findLaunches(rows) {
    const out = [];
    const ok = rows.filter(validRow);
    let restSince = null;
    for (let i = 0; i < ok.length; i++) {
      const r = ok[i];
      const still = Math.max(Math.abs(r.leftActualRPM), Math.abs(r.rightActualRPM)) < 3 && Math.abs(targetRpm(r)) < 3;
      if (still) { if (restSince === null || (i && r.time_ms - ok[i - 1].time_ms > MAX_GAP_MS)) restSince = r.time_ms; continue; }
      if (restSince === null || r.time_ms - restSince < 300 || targetRpm(r) <= 3) { restSince = null; continue; }
      const t0 = r.time_ms, win = [];
      let j = i;
      for (; j < ok.length && ok[j].time_ms - t0 <= LAUNCH_WINDOW_MS; j++) {
        if (win.length && ok[j].time_ms - win.at(-1).time_ms > 400) break;
        win.push(ok[j]);
      }
      restSince = null;
      const peakAsk = Math.max(...win.map(targetRpm));
      const reached = win.find(x => targetRpm(x) >= 20);
      if (!reached || win.length < 8 || Math.abs(mean(win.map(halfTarget))) > 0.5 * peakAsk) { i = j - 1; continue; }
      // Sag: the asked speed falling from its running peak while the wheels
      // still speed up (the body left behind reads as "slow down"), as a share
      // of that peak. In the first 1.5 s, while the rider is told to hold the lean.
      let peak = -Infinity, sag = 0;
      for (let k = 0; k < win.length; k++) {
        const tg = targetRpm(win[k]);
        peak = Math.max(peak, tg);
        let prev = null;
        for (let m = k - 1; m >= 0; m--) if (win[k].time_ms - win[m].time_ms >= 150) { prev = win[m]; break; }
        const speeding = prev && meanRpm(win[k]) > meanRpm(prev) + 1;
        if (peak >= 20 && speeding) sag = Math.max(sag, (peak - tg) / peak * 100);
      }
      out.push({start: t0, end: win.at(-1).time_ms, rows: win, sag, peakAsk, vEnd: speedMS(win.at(-1))});
      i = j - 1;
    }
    return out;
  }
  // Held turns: |asked half difference| over 5 RPM, one direction, for 1.5 s.
  function findTurns(rows, minSeconds = 1.5) {
    const ok = rows.filter(validRow);
    const segs = [];
    for (const sign of [1, -1]) {
      for (const run of runs(ok, r => sign * halfTarget(r) > 5)) {
        if (run.at(-1).time_ms - run[0].time_ms >= minSeconds * 1000) segs.push({sign, rows: run});
      }
    }
    return segs.sort((a, b) => a.rows[0].time_ms - b.rows[0].time_ms).map(s => ({
      ...s, start: s.rows[0].time_ms, end: s.rows.at(-1).time_ms,
      dir: s.sign > 0 ? 'right' : 'left',
      v: mean(s.rows.map(speedMS)),
      yaw: mean(s.rows.map(wheelYaw)),
      alat: mean(s.rows.map(r => Math.abs(speedMS(r) * wheelYaw(r))))
    }));
  }
  // Yaw for one row, rad/s, + = left: the VESC gyros (mean of the fresh ones,
  // DBG SLIP within 60 ms) when there are any, else the wheels (a skidding
  // inside wheel overstates the turn, docs/lean-compensation.html). A gyro
  // value over 8 rad/s is a line the radio garbled.
  function yawAt(row, slip) {
    let best = null;
    for (const s of slip) {
      const d = Math.abs(s.t - row.time_ms);
      if (d <= 60 && (!best || d < Math.abs(best.t - row.time_ms))) best = s;
    }
    const g = best ? [best.gL, best.gR].filter(v => Number.isFinite(v) && Math.abs(v) < 8) : [];
    return g.length ? {yaw: mean(g), source: 'gyro'} : {yaw: wheelYaw(row), source: 'wheels'};
  }
  // 180s from a roll: rolling forward at 0.3 m/s or more when the asked half
  // difference passes 25 RPM. Heading is integrated until 180 degrees, 4 s, or
  // the turn is let go (asked half difference back under 10 RPM for 0.3 s).
  // Turns that never pass 90 degrees are ordinary turns, not 180s, and dropped.
  // drift = how far the chair's middle moved along its heading at the start
  // (toward a defender in front), cm.
  function findPivots(rows, slip) {
    const ok = rows.filter(validRow), out = [];
    for (let i = 1; i < ok.length; i++) {
      const r = ok[i];
      if (Math.abs(halfTarget(r)) < 25 || Math.abs(halfTarget(ok[i - 1])) >= 25) continue;
      if (speedMS(ok[i - 1]) < 0.3) continue;
      const sign = Math.sign(halfTarget(r)); // + = right
      let heading = 0, ahead = 0, j = i, releasedAt = null, reachedAt = null;
      const sources = new Set();
      for (j = i + 1; j < ok.length && ok[j].time_ms - r.time_ms <= 4000; j++) {
        const a = ok[j - 1], b = ok[j], dt = (b.time_ms - a.time_ms) / 1000;
        if (dt > 0.4) break;
        const ya = yawAt(a, slip), yb = yawAt(b, slip);
        sources.add(yb.source);
        const h0 = heading;
        heading += (ya.yaw + yb.yaw) / 2 * dt; // + = left
        ahead += (speedMS(a) + speedMS(b)) / 2 * Math.cos((h0 + heading) / 2) * dt;
        if (-sign * heading >= Math.PI) { reachedAt = b.time_ms; break; }
        if (Math.abs(halfTarget(b)) < 10) { if (releasedAt === null) releasedAt = b.time_ms; else if (b.time_ms - releasedAt >= 300) break; }
        else releasedAt = null;
      }
      const degrees = -sign * heading * 180 / Math.PI;
      if (degrees >= 90) out.push({
        start: r.time_ms, dir: sign > 0 ? 'right' : 'left', degrees,
        seconds: reachedAt === null ? null : (reachedAt - r.time_ms) / 1000,
        drift: ahead * 100, yaw: [...sources].sort().join('+'), v0: speedMS(ok[i - 1])
      });
      i = j;
    }
    return out;
  }

  // ---- scores, one per step ----------------------------------------------------
  // Each returns {found, headline: {label, value, unit, better}, guard, details: [[label, text]], advice}.
  // headline.value is null when the attempt had nothing to score.
  const none = (found, why) => ({found, headline: null, guard: null, details: [], advice: why});
  const settingOf = (ctx, id, fallback) => Number.isFinite(ctx?.settings?.[id]) ? ctx.settings[id] : fallback;
  const cornerOf = a => a.corner || a.cornerAfter || null;
  const SPEED_ASK = 0.1; // a lean asking 10% of full speed (0.5 m/s) is a real "go"
  const NO_ASK = 0.02;

  function scoreStill(a, ctx) {
    const rows = a.rows;
    if (rows.length < 40) return none(`${(rows.length / 20).toFixed(0)} s in LEAN`, 'Sit still in LEAN for at least 10 s, then DISARM.');
    const stray = rows.filter(r => Math.abs(r.speed) > 0.001 || Math.abs(r.turn) > 0.001).length / rows.length * 100;
    const cop = a.cop.filter(p => finite(p.dx, p.dy));
    const wx = quantile(cop.map(p => Math.abs(p.dx)), 0.95), wy = quantile(cop.map(p => Math.abs(p.dy)), 0.95);
    const dz = settingOf(ctx, 91, null);
    const details = [['Wobble, 95th percentile, side / fore-aft', wx === null ? 'no DBG COP' : `${wx.toFixed(2)} / ${wy.toFixed(2)} in`],
      ['Top speed in the attempt', `${summary(a).maxSpeed.toFixed(2)} m/s`]];
    if (dz !== null) details.push(['Deadzone (91)', `${dz.toFixed(2)} in`]);
    let advice = stray < 1 ? 'Still is still. Leave the deadzone.' : 'The chair was asked to move. If the rider really sat still: recalibrate (CAL press) first; if it still moves, raise the deadzone a step (0.05 in).';
    if (dz !== null && wx !== null && Math.max(wx, wy) > dz) advice += ` Wobble ${Math.max(wx, wy).toFixed(2)} in is past the deadzone.`;
    return {found: `${(rows.length / 20).toFixed(0)} s in LEAN`, headline: {label: 'Stray command', value: round(stray, 1), unit: '%', better: 'lower'}, guard: null, details, advice};
  }

  const DIRS = ['forward', 'back', 'left', 'right'];
  const fmtReach = o => o ? DIRS.map(k => o[k].toFixed(2)).join(' / ') : '—';
  function scoreReach(a, ctx) {
    const ends = a.events.filter(e => e.kind === 'cal-end');
    const end = ends.at(-1);
    const start = end && a.events.filter(e => e.kind === 'cal-hold-start' && e.t < end.t).at(-1);
    if (!start || !end) return none('no reach calibration', 'Hold CAL past 4 s, lean to each limit, release. It ends in DISARM.');
    const before = a.corner, after = a.cornerAfter;
    // The reach window: 4 s from first touch (3 s after the 1 s hold started) to
    // the release. Peaks are measured from the neutral this calibration set.
    const n = after?.neutral;
    const cop = inWindow(a.cop, start.t + 3000, end.t).filter(p => finite(p.x, p.y));
    const peak = cop.length && n ? {
      forward: Math.max(...cop.map(p => p.y)) - n.y, back: n.y - Math.min(...cop.map(p => p.y)),
      left: n.x - Math.min(...cop.map(p => p.x)), right: Math.max(...cop.map(p => p.x)) - n.x
    } : null;
    const reach = after?.reach || null;
    const unchanged = reach && before?.reach && DIRS.every(k => Math.abs(reach[k] - before.reach[k]) < 0.005);
    const details = [['Reach before', before?.reach ? `${fmtReach(before.reach)} in` : '—'],
      ['Reach now F / B / L / R', reach ? `${fmtReach(reach)} in` : 'waiting for DBG CORNER'],
      ['Peak lean in the calibration', peak ? `${fmtReach(peak)} in` : 'no DBG COP in the window']];
    let advice = 'Compare with the calibration before. Pin the reach the rider wants: a reach calibration is lost at power-off unless pinned.';
    if (unchanged) {
      const short = peak ? DIRS.filter(k => peak[k] < 1.2).join(', ') : '';
      advice = `The reach did not change: the firmware rejected this calibration (each direction must reach 1.2 in).${short ? ` Too small: ${short}.` : ''} Try again, leaning further.`;
    }
    return {found: unchanged ? 'reach calibration, rejected' : 'reach calibration', headline: reach ? {label: 'Reach F / B / L / R', value: fmtReach(reach), unit: 'in', better: 'match'} : null,
      guard: unchanged ? {label: 'Calibration', value: 'rejected', ok: false, text: 'reach unchanged'} : null, details, advice};
  }

  function scoreCreep(a, ctx) {
    const ok = a.rows.filter(validRow);
    const slow = runs(ok, r => {
      const t = Math.max(Math.abs(r.leftTargetRPM), Math.abs(r.rightTargetRPM));
      return t > 0.5 && t < 15 && Math.abs(r.leftActualRPM) < 20 && Math.abs(r.rightActualRPM) < 20 && Math.abs(halfTarget(r)) < 0.3 * Math.abs(targetRpm(r)) + 0.5;
      // ...and the rider is really asking to move: a mean ask past the VESC's
      // dead band (5.2 RPM), not a near-zero command while sitting.
    }).filter(s => s.at(-1).time_ms - s[0].time_ms >= 1000 && mean(s.map(r => Math.abs(targetRpm(r)))) >= 5.2);
    if (!slow.length) return none('no slow straight stretch', 'Roll straight at walking pace or slower for at least 1 s.');
    // Ripple (lowspeed_report.py): SD of the wheel speed around its 0.5 s average.
    const resid = [];
    for (const s of slow) {
      const avg = movingAverage(s, meanRpm, 250);
      s.forEach((r, i) => resid.push(meanRpm(r) - avg[i]));
    }
    const ripple = Math.sqrt(mean(resid.map(x => x * x)));
    const all = slow.flat();
    const stuck = all.filter(r => Math.abs(r.leftActualRPM) < 1 && Math.abs(r.rightActualRPM) < 1).length / all.length * 100;
    // Lean needed for walking pace (0.6-1.3 m/s): speed command^(1/exponent) of the forward reach.
    const exponent = curveExponent(ctx?.settings?.[30]);
    const walk = a.rows.filter(r => validRow(r) && meanRpm(r) > 0.6 * RPM_PER_MS && meanRpm(r) < 1.3 * RPM_PER_MS && r.speed > 0);
    const leanFrac = walk.length >= 10 ? median(walk.map(r => r.speed ** (1 / exponent))) : null;
    const reachF = settingOf(ctx, 92, cornerOf(a)?.reach?.forward ?? null);
    const details = [['Slow stretches', `${slow.length}, ${(all.length / 20).toFixed(1)} s`],
      ['Wheels stuck at zero while asked to creep', `${stuck.toFixed(0)}%`]];
    if (leanFrac !== null) details.push(['Lean used for walking pace', `${(leanFrac * 100).toFixed(0)}% of the lean range${reachF ? ` (about ${(leanFrac * reachF).toFixed(2)} in of ${reachF.toFixed(2)})` : ''}`]);
    return {found: `${slow.length} slow stretches`, headline: {label: 'Creep ripple', value: round(ripple, 1), unit: 'RPM', better: 'lower'},
      guard: {label: 'Stuck at zero', value: round(stuck, 0), ok: stuck < 50, text: `${stuck.toFixed(0)}% of the creep the wheels did not turn${stuck >= 50 ? ': the curve asks for less than the motors can hold (dead band 5.2 RPM)' : ''}`},
      details, advice: 'Flatter curve (knee y up, e.g. 0.5, 0.3) = more speed for a small lean; steeper (0.5, 0.2) = finer at walking pace.'};
  }

  function scoreLaunch(a, ctx) {
    const launches = findLaunches(a.rows);
    if (!launches.length) return none('no launch', 'Launch from standstill to jogging speed, straight, and hold the lean for 2 s.');
    const gain = settingOf(ctx, 123, 0.2);
    const corner = cornerOf(a);
    const reachF = settingOf(ctx, 92, corner?.reach?.forward ?? 1.9);
    const e = curveExponent(ctx?.settings?.[30]);
    const ask = y => forwardAsk(y, corner, reachF, e);
    // Self-push (new): the launch shift alone made a real "go" out of a lean
    // that asks for nothing (the firmware adds gain x accel, at most 1 in).
    const throwGroups = [], blcAll = [];
    for (const l of launches) {
      const blc = inWindow(a.blc, l.start, l.end).filter(p => finite(p.a, p.y));
      throwGroups.push(blc.filter(p => p.a > 0.3).map(p => [p.a, p.y]));
    }
    for (const p of a.blc) if (finite(p.a, p.y)) blcAll.push(p);
    const push = corner ? episodes(blcAll, p => p.a > 0 && ask(p.y) <= NO_ASK && ask(p.y + Math.min(gain * Math.min(p.a, 4), 1)) >= SPEED_ASK) : null;
    const sags = launches.map(l => l.sag);
    const thrown = pooledSlope(throwGroups);
    const details = [['Launches', `${launches.length}; sag each ${sags.map(s => s.toFixed(0)).join(', ')}%`],
      ['Speed 1.5 s in', `${median(launches.map(l => l.vEnd)).toFixed(2)} m/s (median)`],
      ['Body left behind (estimate)', throwText(thrown, -1)]];
    return {found: `${launches.length} launches`, headline: {label: 'Launch sag', value: round(median(sags), 0), unit: '% of the ask', better: 'lower'},
      guard: push ? {label: 'Self-push', value: push.count, ok: push.count === 0, text: push.count ? `${push.count} times the launch compensation made a "go" the rider was not leaning for (${push.ticks} samples). Step 123 down.` : 'none'} : {label: 'Self-push', value: null, ok: true, text: 'no DBG CORNER yet: cannot check'},
      details, advice: 'Sag over about 20%: step 123 up by 0.05. Any self-push: step it down.'};
  }

  function scoreBrake(a, ctx) {
    const all = findStops(a.rows);
    const stops = all.filter(s => s.done && !s.relean);
    if (!stops.length) return none(all.length ? `${all.length} slowdowns, none to a stop` : 'no stop from 1 m/s', 'Launch to half speed or more, then lean back and hold it until the chair stops, straight.');
    const corner = cornerOf(a);
    const reachF = settingOf(ctx, 92, corner?.reach?.forward ?? 1.9);
    const e = curveExponent(ctx?.settings?.[30]);
    const ask = y => forwardAsk(y, corner, reachF, e);
    // Self-brake (new; the 12/02 "braked the chair to a stop by itself 47
    // times"): rolling and slowing, the measured lean asks for a real "go" and
    // the compensated one (DBG BLC yc) asks for nothing.
    const blc = a.blc.filter(p => finite(p.a, p.y, p.yc));
    const brake = corner ? episodes(blc, p => p.a < 0 && ask(p.y) >= SPEED_ASK && ask(p.yc) <= NO_ASK) : null;
    const thrown = pooledSlope(stops.map(s => inWindow(a.blc, s.start, s.end).filter(p => finite(p.a, p.y) && p.a < -0.3).map(p => [p.a, p.y])));
    const rebounds = stops.map(s => s.rebound);
    const details = [['Stops', `${stops.length}; rebound each ${rebounds.map(r => r.toFixed(0)).join(', ')} RPM`],
      ['From / mean deceleration', `${median(stops.map(s => s.v0)).toFixed(2)} m/s / ${median(stops.map(s => s.decel)).toFixed(2)} m/s² (medians)`],
      ['Body thrown forward (estimate)', throwText(thrown, -1)]];
    return {found: `${stops.length} stops`, headline: {label: 'Stop rebound', value: round(median(rebounds), 0), unit: 'RPM', better: 'lower'},
      guard: brake ? {label: 'Self-brake', value: brake.count, ok: brake.count === 0, text: brake.count ? `${brake.count} times the braking compensation turned a forward lean into "stop" (${brake.ticks} samples). Step 97 down.` : 'none'} : {label: 'Self-brake', value: null, ok: true, text: 'no DBG CORNER yet: cannot check'},
      details, advice: 'Rebound over about 15 RPM: step 97 up by 0.05. Any self-brake: step it down.'};
  }

  function scoreCruise(a, ctx) {
    const ok = a.rows.filter(validRow);
    const cruise = runs(ok, r => meanRpm(r) > 0.5 * RPM_PER_MS && Math.abs(halfTarget(r)) < 10).filter(s => s.at(-1).time_ms - s[0].time_ms >= 1500);
    if (!cruise.length) return none('no straight roll of 1.5 s', 'Cruise straight above 0.5 m/s for a few seconds.');
    // Rocking (E16): the asked speed's swing around its own 1 s average.
    const resid = [];
    for (const s of cruise) {
      const avg = movingAverage(s, targetRpm, 500);
      s.forEach((r, i) => resid.push(targetRpm(r) - avg[i]));
    }
    const rocking = Math.sqrt(mean(resid.map(x => x * x)));
    const lag = bestLag(cruise, targetRpm, meanRpm, 800, 5);
    return {found: `${cruise.length} straight stretches, ${(cruise.flat().length / 20).toFixed(0)} s`,
      headline: {label: 'Forward rocking', value: round(rocking, 1), unit: 'RPM', better: 'lower'},
      guard: lag === null ? null : {label: 'Forward lag', value: lag, ok: true, text: `${lag} ms from asked to wheel speed (compare between attempts; 350-450 ms on the 12/02 ride Mason liked, by lowspeed_report.py)`},
      details: [['Rocking, as % of full command', `${(rocking / FULL_RPM * 100).toFixed(1)}%`]],
      advice: 'Smoothing (70) adds delay, and delay made the rocking worse on 12/02. Prefer less.'};
  }

  function scoreSlowTurn(a, ctx) {
    const turns = findTurns(a.rows).filter(s => s.v < 1.0);
    if (!turns.length) return none('no slow held turn', 'Hold a walking-pace turn for at least 1.5 s each way.');
    const cv = turns.map(s => { const m = mean(s.rows.map(r => Math.abs(r.turn))); return m > 0 ? sd(s.rows.map(r => Math.abs(r.turn))) / m * 100 : null; }).filter(Number.isFinite);
    const rate = dir => { const t = turns.filter(s => s.dir === dir); return t.length ? mean(t.map(s => Math.abs(s.yaw))) * 180 / Math.PI : null; };
    const L = rate('left'), R = rate('right');
    const details = [['Held turns', turns.map(s => `${s.dir} ${((s.end - s.start) / 1000).toFixed(1)} s`).join(', ')],
      ['Turn rate left / right', `${L === null ? '—' : L.toFixed(0)} / ${R === null ? '—' : R.toFixed(0)} deg/s`]];
    const asym = L !== null && R !== null ? Math.abs(L - R) / Math.max(L, R) * 100 : null;
    return {found: `${turns.length} slow turns`, headline: {label: 'Turn variation', value: round(median(cv), 0), unit: '%', better: 'lower'},
      guard: asym === null ? {label: 'Left / right', value: null, ok: true, text: 'turn both ways to compare'} : {label: 'Left / right', value: round(asym, 0), ok: asym <= 20, text: `${asym.toFixed(0)}% apart${asym > 20 ? ': check the side reach (94, 95) and the neutral' : ''}`},
      details, advice: 'A square law (0.5, 0.25) felt "awful" on 12/02. Move the knee y in 0.05 steps.'};
  }

  function scoreFastTurn(a, ctx) {
    const turns = findTurns(a.rows).filter(s => s.v >= 1.2);
    if (!turns.length) return none('no held turn at speed', 'Circle at 1.5 m/s or more for at least 1.5 s each way.');
    // Dropouts (new; the 12/05 "polygon"): the turn command falls under 40% of
    // the segment's median and comes back over 60%.
    let drops = 0, seconds = 0;
    for (const s of turns) {
      const m = median(s.rows.map(r => Math.abs(r.turn)));
      let low = false;
      for (const r of s.rows) {
        const v = Math.abs(r.turn);
        if (!low && v < 0.4 * m) { low = true; drops++; }
        else if (low && v > 0.6 * m) low = false;
      }
      seconds += (s.end - s.start) / 1000;
    }
    const rate = drops / seconds * 10;
    // Body throw (pooled within each turn): CoP x against lateral acceleration,
    // from the gyros where DBG SLIP has them (the firmware's own source).
    const pairs = turns.map(s => s.rows.map(r => {
      const p = a.blc.find(b => Math.abs(b.t - r.time_ms) <= 30 && Number.isFinite(b.x));
      return p ? [speedMS(r) * yawAt(r, a.slip).yaw, p.x] : null;
    }).filter(Boolean));
    // Information only: in a turn the rider steers by leaning, so their own
    // lean moves with the lateral acceleration too. Replayed on 12/05 and
    // 12/08 it came out between -0.15 and 0.8, never steady enough to tune on.
    const thrown = pooledSlope(pairs);
    return {found: `${turns.length} turns at speed, ${seconds.toFixed(0)} s`, headline: {label: 'Turn dropouts', value: round(rate, 1), unit: 'per 10 s', better: 'lower'},
      guard: {label: 'Sit-up test', value: null, ok: true, text: 'ask the rider: can they still end the turn by sitting up? If not, step 125 down.'},
      details: [['Turns', turns.map(s => `${s.dir} ${s.v.toFixed(1)} m/s ${s.alat.toFixed(1)} m/s²`).join(', ')],
        ['Body thrown outward (estimate, not for tuning)', throwText(thrown)],
        ['Turn lean compensation (125)', `${settingOf(ctx, 125, 0.235)} in per m/s² (firmware cap 0.3, under the 0.33 measured on 12/05)`]],
      advice: 'Dropouts: step 125 up by 0.03 (firmware cap 0.3). Turn holds itself: step it down.'};
  }

  function scoreSTurn(a, ctx) {
    const ok = a.rows.filter(validRow);
    const rolling = runs(ok, r => meanRpm(r) > 0.8 * RPM_PER_MS).filter(s => s.length >= 20);
    let flips = 0;
    for (const s of rolling) {
      let side = 0;
      for (const r of s) {
        const h = halfTarget(r);
        if (Math.abs(h) < 5) continue;
        if (side && Math.sign(h) !== side) flips++;
        side = Math.sign(h);
      }
    }
    if (!rolling.length || flips < 2) return none(`${flips} swings`, 'S-turns at speed: at least three swings.');
    const lag = bestLag(rolling, halfTarget, halfActual, 600, 5);
    const slew = [];
    for (const s of rolling) for (let i = 1; i < s.length; i++) {
      const dt = (s[i].time_ms - s[i - 1].time_ms) / 1000;
      if (dt > 0 && dt <= 0.11) slew.push(Math.abs(halfActual(s[i]) - halfActual(s[i - 1])) / dt);
    }
    const p95 = quantile(slew, 0.95);
    return {found: `${flips} swings`, headline: lag === null ? null : {label: 'Turn lag', value: lag, unit: 'ms', better: 'lower'},
      guard: p95 === null ? null : {label: 'Turn slew (95th pct)', value: round(p95, 0), ok: true, text: `${p95.toFixed(0)} RPM/s of half difference: climbs when it gets jerky`},
      details: [['Turn max rate (121) / response time (120)', `${settingOf(ctx, 121, 120)} RPM/s / ${settingOf(ctx, 120, 0.04)} s`]],
      advice: '120 RPM/s felt great on 12/02; 200 and 400 were jerky. Change in steps of 20.'};
  }

  function scorePivot(a, ctx) {
    const p = findPivots(a.rows, a.slip);
    const done = p.filter(x => x.seconds !== null);
    if (!p.length) return none('no 180 from a roll', 'Roll at walking pace, then turn 180 each way.');
    const details = [['Turns past 90°', p.map(x => `${x.dir} ${x.seconds === null ? `${x.degrees.toFixed(0)}° only` : `${x.seconds.toFixed(2)} s`}`).join(', ')],
      ['Yaw from', [...new Set(p.map(x => x.yaw))].join(', ')],
      ['Pivot spin speed (128)', `${settingOf(ctx, 128, 62)} RPM`]];
    return {found: `${p.length} turns, ${done.length} reached 180`, headline: done.length ? {label: 'Time to 180', value: round(median(done.map(x => x.seconds)), 2), unit: 's', better: 'lower'} : null,
      guard: null, details, advice: 'Pivot spin speed (128): 52 = no extra. Step 5 RPM.'};
  }
  function scorePivotDrift(a, ctx) {
    const p = findPivots(a.rows, a.slip).filter(x => x.seconds !== null);
    if (!p.length) return none('no complete 180 from a roll', 'Roll at walking pace, then turn 180 each way.');
    return {found: `${p.length} complete 180s`, headline: {label: 'Forward drift in the 180', value: round(median(p.map(x => x.drift)), 0), unit: 'cm', better: 'lower'},
      guard: {label: 'Time to 180', value: round(median(p.map(x => x.seconds)), 2), ok: true, text: `${median(p.map(x => x.seconds)).toFixed(2)} s (median)`},
      details: [['Each', p.map(x => `${x.dir} ${x.drift.toFixed(0)} cm from ${x.v0.toFixed(1)} m/s`).join(', ')],
        ['Pivot lead limit (130)', `${settingOf(ctx, 130, 10)} RPM`]],
      advice: 'Pivot lead limit (130): 10 RPM now; 20 cut into the defender on 12/05. Lower holds the forward wheel back harder.'};
  }

  const scorers = {still: scoreStill, reach: scoreReach, creep: scoreCreep, launch: scoreLaunch, brake: scoreBrake,
    cruise: scoreCruise, slowturn: scoreSlowTurn, fastturn: scoreFastTurn, sturn: scoreSTurn, pivot: scorePivot, pivotdrift: scorePivotDrift};
  function score(stepKey, attempt, ctx = {}) {
    if (!attempt) return none('no attempt yet', 'Ride the maneuver in LEAN, then DISARM.');
    return scorers[stepKey](attempt, ctx);
  }
  function summary(attempt) {
    return {start: attempt.start, end: attempt.end, seconds: (attempt.end - attempt.start) / 1000, rows: attempt.rows.length,
      weight: median(attempt.rows.map(r => r.userWeight)), maxSpeed: Math.max(0, ...attempt.rows.filter(validRow).map(r => Math.abs(speedMS(r))))};
  }

  return {steps, riderSettings, neverSend, RPM_PER_MS, FULL_RPM, TRACK_M, parseRow, parseCorner, createState, handleRow, handleLine, feed,
    current, settled, score, summary, findStops, findLaunches, findTurns, findPivots, pooledSlope, bestLag, quantile};
})();
if (typeof module !== 'undefined') module.exports = TuningScore;
