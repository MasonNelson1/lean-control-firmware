// LEAN booth screen: attract (reel + recorded ride), live ride, ride recap. Read-only: this page never sends
// anything to the server beyond GETs, and nothing at all to the chair.
"use strict";
const RPM_MS = 0.0319, TRACK = 0.94, SQUARE = 4.572;   // wheel RPM -> m/s (24" wheels), track width, 15 ft
const K = { t: 0, F: 1, B: 2, L: 3, R: 4, speed: 6, turn: 7, la: 12, ra: 13, mode: 17 };  // LIVE_KEYS indexes
const HOW_MS = 9000;
const STALE_MS = 3500, RECAP_MS = 15000, DELAY_MS = 220;
const COP_GAIN = 1.9, MOVED_M = 1.0, MOVED_DEG = 60;
const $ = (id) => document.getElementById(id);
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const lerp = (a, b, k) => a + (b - a) * k;

// ===================================================================== one ride: samples, odometry, stats
class Ride {
  constructor() {
    this.s = [];                 // recent samples (seat), {vt,F,B,L,R,speed,turn,cx,cy}
    this.pts = [{ x: 0, y: 0, h: 0, vt: 0 }];
    this.x = 0; this.y = 0; this.h = 0; this.dist = 0; this.ms = 0; this.turnAbs = 0;
    this.quarters = 0; this.anchor = 0;
    this.lastT = null; this.vt = 0; this.prev = null; this.base = null;
    this.play = null; this.ended = false;
  }
  add(r) {
    let dt = this.lastT == null ? 0 : (r.t - this.lastT) / 1000;
    const gap = dt < 0 || dt > 0.5;
    this.lastT = r.t;
    this.vt += gap ? 80 : dt * 1000;
    if (!gap && this.prev && dt > 0) {
      const la = (this.prev.la + r.la) / 2, ra = (this.prev.ra + r.ra) / 2;
      const v = (la + ra) / 2 * RPM_MS, w = (ra - la) * RPM_MS / TRACK;   // w > 0 = turning left
      const h0 = this.h;
      this.h += w * dt;
      const hm = (h0 + this.h) / 2;
      this.x += -Math.sin(hm) * v * dt; this.y += Math.cos(hm) * v * dt;
      this.dist += Math.abs(v) * dt; this.ms += dt * 1000; this.turnAbs += Math.abs(w * dt);
      const d = this.h - this.anchor;                                   // a turn = 90 deg, with hysteresis
      if (Math.abs(d) >= Math.PI / 2) { this.quarters++; this.anchor += Math.sign(d) * Math.PI / 2; }
      this.pts.push({ x: this.x, y: this.y, h: this.h, vt: this.vt });
    }
    // centre of pressure: x right, y front (F=front-left, B=back-left, L=back-right, R=front-right)
    const tot = r.F + r.B + r.L + r.R;
    let cx = 0, cy = 0, on = tot > 150;
    if (on) {
      const rx = ((r.R + r.L) - (r.F + r.B)) / tot, ry = ((r.F + r.R) - (r.B + r.L)) / tot;
      if (!this.base) this.base = { x: rx, y: ry };
      const k = clamp(dt / 15, 0, 0.05);                                // neutral drifts slowly with the rider
      this.base.x = lerp(this.base.x, rx, k); this.base.y = lerp(this.base.y, ry, k);
      cx = clamp((rx - this.base.x) * COP_GAIN, -0.95, 0.95);
      cy = clamp((ry - this.base.y) * COP_GAIN, -0.95, 0.95);
    }
    const sh = on ? [r.F / tot, r.R / tot, r.B / tot, r.L / tot] : [0, 0, 0, 0];  // FL, FR, BL, BR
    this.s.push({ vt: this.vt, speed: r.speed, turn: r.turn, cx, cy, on: on ? 1 : 0, sh });
    if (this.s.length > 400) this.s.splice(0, 100);
    this.prev = r;
  }
  moved() { return this.dist >= MOVED_M || this.turnAbs * 57.3 >= MOVED_DEG; }
  // the render clock: runs a little behind the newest sample and eases toward it
  tick(dtMs) {
    const target = this.vt - DELAY_MS;
    if (this.play == null || Math.abs(target - this.play) > 1500) this.play = target;
    else this.play += dtMs * clamp(1 + (target - this.play) / 400, 0.3, 1.8);
    return this.play;
  }
  sample(vt) {
    const s = this.s;
    if (!s.length) return null;
    if (vt <= s[0].vt) return s[0];
    for (let i = s.length - 1; i > 0; i--) {
      if (s[i - 1].vt <= vt) {
        const a = s[i - 1], b = s[i], k = b.vt > a.vt ? clamp((vt - a.vt) / (b.vt - a.vt), 0, 1) : 1;
        return { vt, speed: lerp(a.speed, b.speed, k), turn: lerp(a.turn, b.turn, k), cx: lerp(a.cx, b.cx, k),
                 cy: lerp(a.cy, b.cy, k), on: lerp(a.on, b.on, k), sh: a.sh.map((v, j) => lerp(v, b.sh[j], k)) };
      }
    }
    return s[s.length - 1];
  }
  head(vt) {   // the path's head, interpolated
    const p = this.pts;
    let i = p.length - 1;
    while (i > 0 && p[i].vt > vt) i--;
    const a = p[i], b = p[i + 1];
    if (!b) return a;
    const k = clamp((vt - a.vt) / Math.max(1, b.vt - a.vt), 0, 1);
    return { x: lerp(a.x, b.x, k), y: lerp(a.y, b.y, k), h: lerp(a.h, b.h, k), vt, i };
  }
}

// ===================================================================== canvas helpers
function fit(cv) {
  const dpr = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
  }
  const g = cv.getContext("2d");
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.clearRect(0, 0, w, h);
  return { g, w, h };
}
function rrect(g, x, y, w, h, r) {
  g.beginPath(); g.moveTo(x + r, y); g.arcTo(x + w, y, x + w, y + h, r); g.arcTo(x + w, y + h, x, y + h, r);
  g.arcTo(x, y + h, x, y, r); g.arcTo(x, y, x + w, y, r); g.closePath();
}
function arrowHead(g, x, y, ang, size) {
  g.beginPath(); g.moveTo(x + Math.cos(ang) * size, y + Math.sin(ang) * size);
  g.lineTo(x + Math.cos(ang + 2.5) * size, y + Math.sin(ang + 2.5) * size);
  g.lineTo(x + Math.cos(ang - 2.5) * size, y + Math.sin(ang - 2.5) * size); g.closePath(); g.fill();
}

// ===================================================================== the seat (hero)
// Smoothed per canvas, so a recorded panel and the live hero don't share state.
function seatView() { return { cx: 0, cy: 0, sp: 0, tu: 0, on: 0, sh: [0.25, 0.25, 0.25, 0.25], trail: [] }; }
function drawSeat(cv, ride, vt, st, dtMs) {
  const { g, w, h } = fit(cv);
  const size = Math.min(w, h) * 0.62, ox = w / 2, oy = h / 2 + size * 0.06, half = size / 2;
  const s = ride && ride.sample(vt);
  const k = 1 - Math.exp(-dtMs / 110);
  if (s) {
    st.cx = lerp(st.cx, s.cx, k); st.cy = lerp(st.cy, s.cy, k); st.on = lerp(st.on, s.on, k);
    st.sp = lerp(st.sp, s.speed, k); st.tu = lerp(st.tu, s.turn, k);
    st.sh = st.sh.map((v, j) => lerp(v, s.sh[j], k));
  } else {
    st.on = lerp(st.on, 0, k); st.sp = lerp(st.sp, 0, k); st.tu = lerp(st.tu, 0, k);
  }
  // the chair from above: wheels, frame, footrest at the front (top)
  g.fillStyle = "#1B3348";
  rrect(g, ox - half - size * 0.17, oy - half * 0.95, size * 0.09, size * 0.95, size * 0.045); g.fill();
  rrect(g, ox + half + size * 0.08, oy - half * 0.95, size * 0.09, size * 0.95, size * 0.045); g.fill();
  rrect(g, ox - half * 0.55, oy - half - size * 0.22, size * 0.55, size * 0.07, size * 0.03); g.fill();
  g.fillStyle = "#132A3C"; g.strokeStyle = "#35546F"; g.lineWidth = 2;
  rrect(g, ox - half, oy - half, size, size, size * 0.12); g.fill(); g.stroke();
  // the four sensors: brighter as they take more of the weight than an even share
  const pads = [[-1, -1], [1, -1], [-1, 1], [1, 1]];
  pads.forEach(([px, py], j) => {
    const x = ox + px * half * 0.68, y = oy + py * half * 0.68, heat = clamp((st.sh[j] - 0.12) / 0.35, 0, 1) * st.on;
    g.beginPath(); g.arc(x, y, size * 0.055, 0, 7);
    g.fillStyle = `rgba(255,154,60,${0.12 + heat * 0.8})`; g.fill();
    g.strokeStyle = `rgba(255,197,138,${0.25 + heat * 0.6})`; g.lineWidth = 2; g.stroke();
  });
  // weight: a glow at the centre of pressure, with a short fading trail
  const px = ox + st.cx * half * 0.8, py = oy - st.cy * half * 0.8;
  st.trail.push({ x: st.cx, y: st.cy, a: st.on });
  if (st.trail.length > 40) st.trail.shift();
  st.trail.forEach((p, i) => {
    const a = (i / st.trail.length) * 0.35 * p.a;
    g.beginPath(); g.arc(ox + p.x * half * 0.8, oy - p.y * half * 0.8, size * 0.03, 0, 7);
    g.fillStyle = `rgba(255,154,60,${a})`; g.fill();
  });
  if (st.on > 0.05) {
    const gr = g.createRadialGradient(px, py, 0, px, py, size * 0.34);
    gr.addColorStop(0, `rgba(255,200,140,${0.95 * st.on})`); gr.addColorStop(0.25, `rgba(255,154,60,${0.6 * st.on})`);
    gr.addColorStop(1, "rgba(255,154,60,0)");
    g.fillStyle = gr; g.beginPath(); g.arc(px, py, size * 0.34, 0, 7); g.fill();
    g.beginPath(); g.arc(px, py, size * 0.035, 0, 7); g.fillStyle = `rgba(255,240,225,${st.on})`; g.fill();
  }
  // what the chair is asked to do: the path it would take in the next second
  g.strokeStyle = "#7CD3FF"; g.fillStyle = "#7CD3FF"; g.lineCap = "round"; g.lineWidth = Math.max(3, size * 0.022);
  const sp = st.sp, tu = st.tu;
  if (Math.abs(sp) > 0.04) {
    let x = ox, y = oy, th = 0;
    const n = 24, len = size * 0.95 * clamp(Math.abs(sp), 0.15, 1), w = tu * 2.4 * Math.sign(sp || 1);
    g.beginPath(); g.moveTo(x, y);
    for (let i = 0; i < n; i++) {
      x += Math.sin(th) * Math.sign(sp) * len / n; y -= Math.cos(th) * Math.sign(sp) * len / n; th += w / n;
      g.lineTo(x, y);
    }
    g.globalAlpha = 0.95; g.stroke();
    const ang = Math.atan2(-Math.cos(th) * Math.sign(sp), Math.sin(th) * Math.sign(sp));
    arrowHead(g, x, y, ang, size * 0.06); g.globalAlpha = 1;
  } else if (Math.abs(tu) > 0.06) {   // spinning on the spot: an arc around the seat
    const r = size * 0.78, a0 = -Math.PI / 2, sweep = clamp(tu, -1, 1) * 2.2;
    g.beginPath(); g.arc(ox, oy, r, a0, a0 + sweep, sweep < 0); g.stroke();
    const ae = a0 + sweep;
    arrowHead(g, ox + Math.cos(ae) * r, oy + Math.sin(ae) * r, ae + Math.sign(sweep) * Math.PI / 2, size * 0.06);
  }
  g.beginPath(); g.arc(ox, oy, size * 0.018, 0, 7); g.fillStyle = "#7CD3FF"; g.fill();
}

// ===================================================================== the path
function pathView() { return { cx: 0, cy: 0, span: 4, init: false }; }
function drawPath(cv, ride, vt, view, opt) {
  const { g, w, h } = fit(cv);
  if (!ride) return;
  const all = ride.pts, from = opt.windowMs ? vt - opt.windowMs : -Infinity;
  const hd = ride.head(vt);
  let i0 = 0;
  while (i0 < all.length - 1 && all[i0].vt < from) i0++;
  const pts = all.slice(i0, (hd.i ?? all.length - 1) + 1);
  pts.push(hd);
  let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
  for (const p of pts) { x0 = Math.min(x0, p.x); x1 = Math.max(x1, p.x); y0 = Math.min(y0, p.y); y1 = Math.max(y1, p.y); }
  if (opt.square) { x0 = Math.min(x0, -0.6); x1 = Math.max(x1, 0.6); y0 = Math.min(y0, -0.6); y1 = Math.max(y1, 0.6); }
  const span = Math.max(3, (x1 - x0) * h / w, y1 - y0) * 1.25, cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  const k = view.init ? (opt.snap ? 1 : 0.04) : 1;
  view.cx = lerp(view.cx, cx, k); view.cy = lerp(view.cy, cy, k); view.span = lerp(view.span, span, k); view.init = true;
  const sc = h / view.span, X = (x) => w / 2 + (x - view.cx) * sc, Y = (y) => h / 2 - (y - view.cy) * sc;
  // a quiet 1 m grid
  g.fillStyle = "rgba(138,163,181,0.16)";
  for (let gx = Math.floor(view.cx - w / sc / 2); gx <= view.cx + w / sc / 2; gx++)
    for (let gy = Math.floor(view.cy - view.span / 2); gy <= view.cy + view.span / 2; gy++) {
      g.beginPath(); g.arc(X(gx), Y(gy), 1.6, 0, 7); g.fill();
    }
  if (opt.square) {   // the 15 x 15 ft riding area, centred on the start (decorative)
    g.strokeStyle = "rgba(234,241,245,0.12)"; g.lineWidth = 1.5; g.setLineDash([8, 8]);
    g.strokeRect(X(-SQUARE / 2), Y(SQUARE / 2), SQUARE * sc, SQUARE * sc); g.setLineDash([]);
  }
  // the line, fading with age, drawn in short runs
  const n = opt.drawTo != null ? Math.max(2, Math.floor(pts.length * opt.drawTo)) : pts.length;
  const fade = opt.fadeMs || 0, lw = Math.max(3, Math.min(w, h) * 0.011);
  g.lineCap = "round"; g.lineJoin = "round"; g.lineWidth = lw;
  for (let i = 1; i < n; i += 12) {
    const j = Math.min(n - 1, i + 12), age = vt - pts[i].vt;
    const a = fade ? clamp(1 - age / fade, 0.12, 1) : 1;
    g.strokeStyle = `rgba(124,211,255,${a})`;
    g.beginPath(); g.moveTo(X(pts[i - 1].x), Y(pts[i - 1].y));
    for (let q = i; q <= j; q++) g.lineTo(X(pts[q].x), Y(pts[q].y));
    g.stroke();
  }
  if (opt.start) { g.beginPath(); g.arc(X(0), Y(0), lw * 1.2, 0, 7); g.strokeStyle = "rgba(234,241,245,.7)";
    g.lineWidth = 2; g.stroke(); }
  // the chair at the head
  const p = pts[n - 1];
  g.save(); g.translate(X(p.x), Y(p.y)); g.rotate(-p.h);
  const c = Math.max(9, lw * 3);
  g.fillStyle = "#EAF1F5"; g.beginPath(); g.moveTo(0, -c); g.lineTo(c * 0.75, c * 0.8); g.lineTo(0, c * 0.4);
  g.lineTo(-c * 0.75, c * 0.8); g.closePath(); g.fill(); g.restore();
  // scale bar
  const bx = 18, by = h - 18;
  g.strokeStyle = "rgba(234,241,245,.7)"; g.lineWidth = 2;
  g.beginPath(); g.moveTo(bx, by - 6); g.lineTo(bx, by); g.lineTo(bx + sc, by); g.lineTo(bx + sc, by - 6); g.stroke();
  g.fillStyle = "rgba(234,241,245,.75)"; g.font = `${Math.max(12, h * 0.035)}px Bahnschrift, sans-serif`;
  g.fillText("1 m", bx + sc + 8, by);
}

// ===================================================================== state
let live = null, recap = null, recapUntil = 0, recapStart = 0, standby = null;
let lastRowAt = 0, lastMode = null, esOpen = false;
let state = "attract";
const views = { recSeat: seatView(), liveSeat: seatView(), recPath: pathView(), livePath: pathView(), recapPath: pathView() };

function rowObj(r) {
  return { t: r[K.t], F: r[K.F] || 0, B: r[K.B] || 0, L: r[K.L] || 0, R: r[K.R] || 0, speed: r[K.speed] || 0,
           turn: r[K.turn] || 0, la: r[K.la] || 0, ra: r[K.ra] || 0 };
}
function onRows(rows) {
  for (const r of rows) {
    if (r[K.t] == null) continue;
    lastRowAt = performance.now(); lastMode = r[K.mode];
    // The right-hand panel's live feed: every row, in every mode, so the panel never jumps between rides.
    if (!standby || r[K.t] < standby.lastT || r[K.t] - standby.lastT > 30000) {
      standby = new Ride(); views.sbSeat = seatView(); views.sbPath = pathView();
    }
    standby.add(rowObj(r));
    if (lastMode === "LEAN") {
      if (!live || live.ended || r[K.t] < live.lastT || r[K.t] - live.lastT > 30000) {
        live = new Ride(); views.liveSeat = seatView(); views.livePath = pathView();
      }
      live.add(rowObj(r));
    } else if (live && !live.ended) {
      live.ended = true;
      if (lastMode === "DISARM" && live.moved() && r[K.t] >= live.lastT && r[K.t] - live.lastT < 30000) {
        recap = live; recapStart = performance.now(); recapUntil = recapStart + RECAP_MS; showRecapNumbers(recap);
        views.recapPath = pathView();
      }
    }
  }
}

// the server stream (Pit Wall's /api/stream): only `live` rows and the connection state are used here.
// Python's json writes NaN for missing values, which JSON.parse refuses: read those as null.
const parse = (text) => JSON.parse(text.replace(/-?\bNaN\b|-?\bInfinity\b/g, "null"));
function connect() {
  const es = new EventSource("/api/stream");
  es.onopen = () => { esOpen = true; };
  es.onerror = () => { esOpen = false; };
  es.addEventListener("snapshot", (e) => {
    try { const d = parse(e.data); if (d.status && d.status.live) onRows(d.live.slice(-60)); } catch (_) {}
  });
  es.addEventListener("live", (e) => { try { onRows(parse(e.data)); } catch (_) {} });
  // every STOP the server records (this page, or stop_hotkey.py's middle-click anywhere) flashes the edge
  es.addEventListener("event", (e) => {
    try { const ev = parse(e.data); if (ev.kind === "stop") flashStop(!!(ev.data && ev.data.ok)); } catch (_) {}
  });
}

// ===================================================================== the recorded ride (fallback, always labelled)
const rec = { rows: null, i: 0, ride: null, clock: 0, t0: 0 };
const setText = (id, t) => { const el = $(id); if (el && el.textContent !== t) el.textContent = t; };
let recLabelText = ($("recLabel") || {}).textContent || "Recorded", recNoteText = ($("recNote") || {}).textContent || "";
async function loadReplay() {
  try {
    const d = await (await fetch("/booth/replay.json")).json();
    const ix = (k) => d.keys.indexOf(k);
    const m = { t: ix("time_ms"), F: ix("F"), B: ix("B"), L: ix("L"), R: ix("R"), speed: ix("speed"), turn: ix("turn"),
                la: ix("leftActualRPM"), ra: ix("rightActualRPM") };
    let vt = 0, prev = null;
    rec.rows = d.rows.map((r) => {
      if (prev != null) { const dt = r[m.t] - prev; vt += dt > 0 && dt < 500 ? dt : 80; }
      prev = r[m.t];
      return { vt, r: { t: r[m.t], F: r[m.F], B: r[m.B], L: r[m.L], R: r[m.R], speed: r[m.speed], turn: r[m.turn],
                        la: r[m.la], ra: r[m.ra] } };
    });
    if (d.label) recLabelText = d.label;
    restartReplay();
  } catch (_) { setTimeout(loadReplay, 5000); }
}
function restartReplay() { rec.i = 0; rec.clock = 0; rec.ride = new Ride(); views.recPath = pathView(); }
function advanceReplay(dtMs) {
  if (!rec.rows) return;
  rec.clock += dtMs;
  while (rec.i < rec.rows.length && rec.rows[rec.i].vt <= rec.clock) rec.ride.add(rec.rows[rec.i++].r);
  if (rec.i >= rec.rows.length && rec.clock > rec.rows[rec.rows.length - 1].vt + 1500) restartReplay();
}

// ===================================================================== highlight reel + how-it-works card
const vid = $("vid");
let clips = [], clip = -1, played = 0, howUntil = 0, nextHowNoVideo = performance.now() + 20000, lastVT = 0, stallAt = 0;
async function refreshClips() {
  try {
    const list = await (await fetch("/booth/media/")).json();
    const names = list.map((c) => c.url).join("|");
    if (names !== clips.map((c) => c.url).join("|")) {
      const had = clips.length;
      clips = list.map((c) => ({ url: c.url, bad: 0 }));
      if (!had && clips.length) { clip = -1; nextClip(false); }
    }
  } catch (_) {}
  document.body.classList.toggle("novideo", !clips.some((c) => c.bad < 3));
}
function showHow(ms) { howUntil = performance.now() + ms; }
function nextClip(countIt = true) {
  const ok = clips.filter((c) => c.bad < 3);
  if (!ok.length) { document.body.classList.add("novideo"); return; }
  if (countIt) played++;
  const go = () => {
    clip = (clip + 1) % clips.length;
    let guard = 0;
    while (clips[clip].bad >= 3 && guard++ < clips.length) clip = (clip + 1) % clips.length;
    vid.src = clips[clip].url; stallAt = performance.now();
    if (state === "attract") vid.play().catch(() => {});
  };
  // the how-it-works card between every rotation (Charles 2026-12-10: "every cycle", and longer)
  if (countIt) { showHow(HOW_MS); setTimeout(go, HOW_MS); } else go();
}
vid.addEventListener("ended", () => nextClip());
vid.addEventListener("error", () => { if (clips[clip]) clips[clip].bad++; setTimeout(() => nextClip(false), 500); });
vid.muted = true;

// ===================================================================== frame loop
function setState(s) {
  if (s === state) return;
  state = s;
  document.body.classList.remove("state-attract", "state-live", "state-recap");
  document.body.classList.add("state-" + s);
  if (s === "attract" && clips.length) vid.play().catch(() => {}); else vid.pause();
}
function fmtTime(ms) { const s = Math.floor(ms / 1000); return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`; }
function showRecapNumbers(r) {
  $("rTime").textContent = fmtTime(r.ms); $("rDist").textContent = r.dist.toFixed(1); $("rTurns").textContent = r.quarters;
}

let lastFrame = performance.now();
function frameBody(now) {
  const dt = Math.min(100, now - lastFrame); lastFrame = now;
  const fresh = now - lastRowAt < STALE_MS;
  setState("attract");   // always: the reel on the left, live or recorded data on the right

  advanceReplay(dt);
  const dot = $("dot");
  dot.className = "dot" + (fresh ? " live" : esOpen ? " ok" : "");

  if (state === "attract") {
    // chair on and sending (DISARM): show it live instead of the recording, clearly labelled either way
    const chairOn = fresh && standby && standby.s.length > 0;
    document.body.classList.toggle("chairon", !!chairOn);
    const riding = chairOn && lastMode === "LEAN" && live && !live.ended;
    setText("recLabel", chairOn ? (riding ? "LIVE · riding now" : "LIVE · the chair right now") : recLabelText);
    setText("recNote", !chairOn ? recNoteText : riding
      ? `Riding ${fmtTime(live.ms)} · ${live.dist.toFixed(1)} m · the glow is their weight, the line is their path`
      : "Sit down and lean: the glow follows your weight.");
    if (chairOn) {
      const sv = standby.tick(dt);
      drawSeat($("recSeat"), standby, sv, views.sbSeat, dt);
      drawPath($("recPath"), standby, sv, views.sbPath, { windowMs: 30000, fadeMs: 30000 });
    } else {
      const rv = rec.ride ? rec.ride.tick(dt) : 0;
      drawSeat($("recSeat"), rec.ride, rv, views.recSeat, dt);
      drawPath($("recPath"), rec.ride, rv, views.recPath, { windowMs: 30000, fadeMs: 30000 });
    }
    const novideo = document.body.classList.contains("novideo");
    if (novideo && now > nextHowNoVideo) { showHow(HOW_MS); nextHowNoVideo = now + 30000; }
    if (!novideo && clips.length && !vid.paused) {   // a clip that stops moving gets skipped
      if (vid.currentTime !== lastVT) { lastVT = vid.currentTime; stallAt = now; }
      else if (now - stallAt > 8000) { stallAt = now; if (clips[clip]) clips[clip].bad++; nextClip(false); }
    } else if (!novideo && clips.length && vid.paused && now > howUntil) { vid.play().catch(() => {}); }
  } else if (state === "live") {
    const lv = live.tick(dt);
    drawSeat($("liveSeat"), live, lv, views.liveSeat, dt);
    drawPath($("livePath"), live, lv, views.livePath, { fadeMs: 60000, square: true, start: true });
    $("lTime").textContent = fmtTime(live.ms); $("lDist").textContent = live.dist.toFixed(1);
    $("lTurns").textContent = live.quarters;
  } else if (state === "recap") {
    const k = clamp((now - recapStart) / 2600, 0, 1), ease = 1 - Math.pow(1 - k, 3);
    drawPath($("recapPath"), recap, Infinity, views.recapPath, { square: true, start: true, drawTo: ease, snap: true });
  }
  document.body.classList.toggle("how-on", now < howUntil);
}
// One bad frame (a missing element, an odd row) must never freeze or blank the screen.
function frame(now) {
  try { frameBody(now); } catch (e) { console.error("booth frame", e); }
  requestAnimationFrame(frame);
}

// STOP: middle mouse button anywhere on the page (team only). Pit Wall sends the chair 0x0E 'STOP' through the
// tap's bridge; firmware f0f38cf7 and later treat it as an automatic disarm (safety brake + DISARM).
// The one thing this page sends. A red edge says it went out; amber says it could not be sent.
let stopBusy = false;
async function sendStop() {
  if (stopBusy) return;
  stopBusy = true;
  document.body.classList.remove("stop-ok", "stop-fail"); document.body.classList.add("stop-sending");
  let ok = false;
  try {
    const r = await fetch("/api/stop", { method: "POST", headers: { "X-PitWall": "1", "Content-Type": "application/json" },
                                         body: JSON.stringify({ source: "booth middle-click" }) });
    ok = (await r.json()).ok;
  } catch (_) {}
  document.body.classList.remove("stop-sending");
  flashStop(ok);
  setTimeout(() => { stopBusy = false; }, 800);
}
let stopFlashT = 0;
function flashStop(ok) {
  document.body.classList.remove("stop-ok", "stop-fail", "stop-sending");
  document.body.classList.add(ok ? "stop-ok" : "stop-fail");
  clearTimeout(stopFlashT);
  stopFlashT = setTimeout(() => document.body.classList.remove("stop-ok", "stop-fail"), 2500);
}
document.addEventListener("mousedown", (e) => { if (e.button === 1) { e.preventDefault(); sendStop(); } });
document.addEventListener("auxclick", (e) => { if (e.button === 1) e.preventDefault(); });

// fullscreen: F11, or the f key
document.addEventListener("keydown", (e) => {
  if (e.key === "f" || e.key === "F") {
    if (document.fullscreenElement) document.exitFullscreen().catch(() => {});
    else document.documentElement.requestFullscreen().catch(() => {});
  }
});

connect();
loadReplay();
refreshClips();
setInterval(refreshClips, 30000);
requestAnimationFrame(frame);
