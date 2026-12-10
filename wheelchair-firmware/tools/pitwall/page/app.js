// LEAN Pit Wall page. Everything the team does goes to the server first (and so into the
// history and to the agent); the page only shows what the server says happened.
"use strict";
const $ = (id) => document.getElementById(id);
const K = { t: 0, F: 1, B: 2, L: 3, R: 4, total: 5, speed: 6, turn: 7, lT: 8, rT: 9, lA: 12, rA: 13, mode: 17 };
const RPM_MS = 0.0319, TRACK = 0.94, WINDOW_MS = 30000;
const CALLS = [
  { tag: "jitter", em: "⚡", label: "Jitter" }, { tag: "slow", em: "🐢", label: "Slow" },
  { tag: "threw me", em: "🌀", label: "Threw me" }, { tag: "overshot", em: "🎯", label: "Overshot" },
  { tag: "nailed it", em: "✅", label: "Nailed it" }, { tag: "weird", em: "❓", label: "Weird" },
];
const QUICK = ["back-up delayed", "spin starts late", "throws me in pivots", "cuts into defender", "moves when I shoot",
  "stops too slow", "feels great", "jittery slow turns"];
let S = { events: [], proposals: [], status: {}, live: [] };
let filter = "all";

// ------------------------------------------------------------------ server
async function post(body) {
  const r = await fetch("/api/human", { method: "POST", headers: { "X-PitWall": "1", "Content-Type": "application/json" },
    body: JSON.stringify(body) });
  const j = await r.json();
  if (j.error) toast(j.error);
  return j;
}
function connect() {
  const es = new EventSource("/api/stream");
  es.addEventListener("snapshot", (m) => { const d = JSON.parse(m.data); S.events = d.events; S.proposals = d.proposals;
    S.status = d.status; S.live = d.live; renderAll();
    if (window.onTune) { onTune(d.tune); onDrive(d.drive); } });
  // The Tune panel (tune.js): the engine's state, and the REMOTE run's.
  es.addEventListener("tune", (m) => window.onTune && onTune(JSON.parse(m.data)));
  es.addEventListener("drive", (m) => window.onDrive && onDrive(JSON.parse(m.data)));
  es.addEventListener("event", (m) => { const e = JSON.parse(m.data); S.events.push(e); addFeed(e, true); pending(); });
  es.addEventListener("proposals", (m) => { S.proposals = JSON.parse(m.data); renderCards(); });
  es.addEventListener("status", (m) => { S.status = JSON.parse(m.data); renderStatus(); });
  es.addEventListener("live", (m) => { for (const r of JSON.parse(m.data)) S.live.push(r);
    const cut = (S.live.at(-1)?.[K.t] ?? 0) - WINDOW_MS - 2000; while (S.live.length && S.live[0][K.t] < cut) S.live.shift(); });
  es.onerror = () => { $("live-hint").textContent = "lost the Pit Wall server, reconnecting…"; };
}

// ------------------------------------------------------------------ status bar
function chip(id, text, cls) { const c = $(id); c.querySelector("b").textContent = text; c.className = "chip " + (cls || "") + (id === "chip-ai" ? " ai" : ""); }
function renderStatus() {
  const s = S.status;
  chip("chip-stamp", s.stamp || "—", s.stamp && s.staged?.expect && s.stamp !== s.staged.expect ? "hot" : "");
  chip("chip-staged", s.staged?.expect || "—");
  $("chip-staged").title = "What the Flash button would upload: " + (s.staged?.what || "nothing staged");
  chip("chip-mode", s.mode || "—", s.mode && /LEAN|REMOTE|ARM/.test(s.mode) && !/DISARM/.test(s.mode) ? "hot" : "");
  chip("chip-bt", s.live ? `${s.rate} Hz` : "off", s.live ? "ok" : "bad");
  chip("chip-usb", s.usb ? "in" : "out", s.usb ? "ok" : "");
  chip("chip-ai", s.agent ? "listening" : "away", s.agent ? "ok" : "bad");
  $("chip-fake").hidden = !s.fake;
  $("live-hint").textContent = s.live ? `chair clock ${(s.chair_ms / 1000).toFixed(1)} s` : "no Bluetooth data: press Connect BT";
  const ride = $("btn-ride");
  ride.classList.toggle("on", !!s.ride);
  $("ride-label").textContent = s.ride ? `End ride ${s.ride.n}` : "Start ride";
  rideStart = s.ride ? new Date(s.ride.t0) : null;
  if (s.rider && $("rider").value !== s.rider) {
    if (![...$("rider").options].some((o) => o.value === s.rider)) $("rider").add(new Option(s.rider, s.rider), 1);
    $("rider").value = s.rider;
  }
  const job = $("job");
  job.hidden = !s.job;
  if (s.job) { $("job-title").textContent = s.job.title; $("job-lines").textContent = s.job.lines.join("\n"); }
  for (const b of ["btn-flash", "btn-pull", "btn-btpull", "btn-btpull-all", "btn-tap"]) $(b).disabled = !!s.job;
  $("btn-flash").title = "Upload the staged build over USB: " + (s.staged?.expect || "none") + " " + (s.staged?.what || "");
  seenMarks();
}
let rideStart = null;
setInterval(() => {
  if (!rideStart) { $("ride-timer").textContent = ""; return; }
  const s = Math.floor((Date.now() - rideStart) / 1000);
  $("ride-timer").textContent = `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`;
}, 500);

// ------------------------------------------------------------------ feed
const ACT = new Set(["apply", "flash", "pull", "btpull", "tap", "result", "ride", "rider", "propose", "withdraw"]);
function cat(e) {
  if (e.who === "chair") return "chair";
  if (e.who === "tuner") return "act";
  if (["note", "mark", "send", "say"].includes(e.kind)) return "talk";
  return ACT.has(e.kind) ? "act" : "chair";
}
function esc(s) { return String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c])); }
function addFeed(e, live) {
  if (filter !== "all" && cat(e) !== filter) return;
  const f = $("feed");
  const stick = f.scrollHeight - f.scrollTop - f.clientHeight < 60;
  const d = document.createElement("div");
  const t = e.ts.slice(11, 19), cm = e.chair_ms != null ? ` · ⏱${(e.chair_ms / 1000).toFixed(1)}s` : "", rd = e.ride ? ` · ride ${e.ride}` : "";
  d.dataset.id = e.id;
  if (e.who === "human") {
    d.className = "ev human " + e.kind;
    const em = e.kind === "mark" ? (CALLS.find((c) => c.tag === e.text)?.em || "📍") + " " : e.kind === "send" ? "➜ " : "";
    const what = e.kind === "send" ? `Sent to AI${e.text ? ": " : ""}` : e.kind === "note" ? "" : "";
    d.innerHTML = `<div class="meta">${t}${cm}${rd}<span class="tick" data-id="${e.id}"></span></div><div class="body">${em}${what}${esc(e.text)}</div>`;
  } else if (e.who === "agent") {
    d.className = "ev agent";
    const title = e.kind === "propose" ? "Put a change on deck: " + esc(e.text) : esc(e.data?.title || "");
    const body = e.kind === "propose" ? esc(e.data.gameplay) : e.kind === "withdraw" ? "Withdrew a card: " + esc(e.text) : esc(e.text);
    d.innerHTML = `<div class="meta"><span class="who">AI</span>${t}${cm}${rd}</div>${title ? `<div class="title">${title}</div>` : ""}<div class="body">${body}</div>`;
  } else {
    const ok = e.kind === "result" ? (/applied|staged/.test(e.data?.status) ? " ok" : " fail") : "";
    d.className = `ev ${e.who} ${e.kind}${ok}`;
    d.textContent = `${t}${cm}  ${e.text}`;
  }
  f.appendChild(d);
  if (stick || live) f.scrollTop = f.scrollHeight;
  seenMarks();
}
function renderFeed() { $("feed").innerHTML = ""; for (const e of S.events) addFeed(e, false); $("feed").scrollTop = 1e9; }
function seenMarks() {
  const seen = S.status.agent_seen || 0, here = S.status.agent;
  for (const el of document.querySelectorAll(".tick")) {
    const id = +el.dataset.id, ev = S.events.find((x) => x.id === id);
    const wakes = ev && !["note", "mark"].includes(ev.kind);
    const sentLater = S.events.some((x) => x.kind === "send" && x.id >= id);
    if (id <= seen && (wakes || sentLater)) { el.textContent = "✓ AI saw it"; el.className = "tick seen"; }
    else if (!wakes && !sentLater) { el.textContent = "goes with next send"; el.className = "tick unseen"; }
    else { el.textContent = here ? "… AI reading" : "AI away: it will see this when back"; el.className = "tick unseen"; }
  }
}
function pending() {
  const last = Math.max(0, ...S.events.filter((e) => e.kind === "send").map((e) => e.id));
  const p = S.events.filter((e) => e.id > last && (e.kind === "note" || e.kind === "mark"));
  const n = p.filter((e) => e.kind === "note").length, m = p.length - n;
  $("pending").textContent = p.length ? `${n} note${n === 1 ? "" : "s"} · ${m} mark${m === 1 ? "" : "s"} go with the next send` : "";
}

// ------------------------------------------------------------------ cards
function actionText(a) {
  if (!a) return "";
  if (a.type === "build") return `Flash build ${a.option} over USB`;
  if (a.type === "flash") return `Flash ${a.expect} over USB`;
  if (a.type === "settings") return "Bluetooth: " + a.sets.map((s) => `${s.name} = ${s.value}`).join(", ") + (a.save ? " (then save, DISARM only)" : "") + " · in DISARM or LEAN";
  return a.type;
}
function card(p) {
  const lib = p.source === "library";
  const st = lib ? (p.last || "") : p.status;
  const d = document.createElement("div");
  d.className = `card ${lib ? "lib" : ""} ${lib ? "" : p.status} ${p.source === "tuner" ? "tuner" : ""}`;
  const stamp = p.stamp || p.action?.expect || "";
  d.innerHTML = `
    <div class="card-top"><h3>${esc(p.title)}</h3><span class="badge">${lib ? "LIBRARY" : (p.source === "tuner" ? "AUTO-TUNE #" : "AI #") + p.pid}${stamp ? " · " + stamp : ""}</span></div>
    <div class="sec"><label>What changes</label>${esc(p.change)}</div>
    <div class="sec game"><label>In the game you should feel</label>${esc(p.gameplay)}</div>
    <div class="sec"><label>Watch for / test</label>${esc(p.watch)}</div>
    ${p.undo ? `<div class="sec"><label>If it's worse</label>${esc(p.undo)}</div>` : ""}
    ${p.risk ? `<div class="risk">⚠ ${esc(p.risk)}</div>` : ""}
    <div class="act"><code>${esc(actionText(p.action))}</code><span class="state">${esc(st)}</span></div>`;
  const act = d.querySelector(".act");
  const usable = lib || ["open", "failed", "staged"].includes(p.status);
  if (usable) {
    if (p.action.type !== "settings") {
      const stage = document.createElement("button"); stage.textContent = "Stage only";
      stage.onclick = () => confirmApply(p, false); act.appendChild(stage);
    }
    const go = document.createElement("button"); go.className = "primary";
    go.textContent = p.action.type === "settings" ? "Set over BT" : "Flash now";
    go.onclick = () => confirmApply(p, true); act.appendChild(go);
  }
  return d;
}
function renderCards() {
  const ai = S.proposals.filter((p) => p.source !== "library" && p.status !== "withdrawn");
  const box = $("cards"); box.innerHTML = "";
  if (!ai.length) box.innerHTML = `<div class="empty">Nothing on deck yet. Tell the AI what you felt, and it will put a change here.</div>`;
  for (const p of ai) box.appendChild(card(p));
  const lib = $("lib-cards"); lib.innerHTML = "";
  for (const p of S.proposals.filter((p) => p.source === "library")) lib.appendChild(card(p));
}
function confirmApply(p, flash) {
  const dlg = $("confirm");
  const settings = p.action.type === "settings";
  $("cf-title").textContent = (settings ? "Set over Bluetooth: " : flash ? "Flash: " : "Stage: ") + p.title;
  $("cf-body").textContent = settings ? actionText(p.action) + ". The value is read back from the chair to confirm it."
    : flash ? `${actionText(p.action)}. Chair off, USB in. It pulls the SD card first, then builds, uploads and checks the stamp.`
    : `Make this the build the Flash button uploads, without flashing yet.`;
  $("cf-risk").hidden = !p.risk; $("cf-risk").textContent = "⚠ " + (p.risk || "");
  $("cf-go").textContent = settings ? "Set it" : flash ? "Flash it" : "Stage it";
  dlg.returnValue = "";
  dlg.showModal();
  dlg.onclose = () => { if (dlg.returnValue === "go") post({ kind: "apply", pid: p.pid, flash }); };
}

// ------------------------------------------------------------------ drawing
function sizeCanvas(c) {
  const r = c.getBoundingClientRect(), dpr = devicePixelRatio || 1;
  const w = Math.round(r.width * dpr), h = Math.round(r.height * dpr);
  if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
  const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); return [g, r.width, r.height];
}
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
function drawStrip(c, series, lo, hi) {
  const [g, w, h] = sizeCanvas(c); g.clearRect(0, 0, w, h);
  const rows = S.live; if (!rows.length) return;
  const t1 = rows.at(-1)[K.t], t0 = t1 - WINDOW_MS;
  const X = (t) => ((t - t0) / WINDOW_MS) * w, Y = (v) => h - 6 - ((v - lo) / (hi - lo)) * (h - 12);
  g.strokeStyle = "#232b3d"; g.lineWidth = 1;
  g.beginPath(); g.moveTo(0, Y(0)); g.lineTo(w, Y(0)); g.stroke();
  for (let s = Math.ceil(t0 / 5000) * 5000; s < t1; s += 5000) { g.beginPath(); g.moveTo(X(s), 0); g.lineTo(X(s), h); g.stroke(); }
  // events on the chair clock
  for (const e of S.events) {
    if (e.chair_ms == null || e.chair_ms < t0 || e.who === "chair" && e.kind === "mode") continue;
    const x = X(e.chair_ms);
    g.strokeStyle = e.who === "agent" ? css("--ai") : e.kind === "mark" ? css("--warn") : e.who === "human" ? css("--human") : "#55607a";
    g.setLineDash([3, 3]); g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h); g.stroke(); g.setLineDash([]);
    if (e.kind === "mark") { g.font = "13px sans-serif"; g.fillText(CALLS.find((k) => k.tag === e.text)?.em || "📍", x + 2, 14); }
  }
  for (const s of series) {
    g.strokeStyle = s.color; g.lineWidth = s.width || 1.8; g.setLineDash(s.dash || []);
    g.beginPath(); let first = true;
    for (const r of rows) { const v = r[s.k]; if (v == null || r[K.t] < t0) continue;
      const x = X(r[K.t]), y = Y(Math.max(lo, Math.min(hi, v))); first ? g.moveTo(x, y) : g.lineTo(x, y); first = false; }
    g.stroke(); g.setLineDash([]);
  }
}
function drawSeat() {
  const [g, w, h] = sizeCanvas($("seat")); g.clearRect(0, 0, w, h);
  const cx = w / 2, cy = h / 2, R = w * 0.42;
  g.strokeStyle = "#232b3d"; g.lineWidth = 1;
  for (const f of [1, 0.5]) { g.beginPath(); g.arc(cx, cy, R * f, 0, 7); g.stroke(); }
  g.beginPath(); g.moveTo(cx - R, cy); g.lineTo(cx + R, cy); g.moveTo(cx, cy - R); g.lineTo(cx, cy + R); g.stroke();
  g.fillStyle = "#55607a"; g.font = "10px sans-serif"; g.fillText("FWD", cx - 10, cy - R - 4); g.fillText("BACK", cx - 13, cy + R + 12);
  const rows = S.live.slice(-60);
  rows.forEach((r, i) => {
    const tot = (r[K.F] + r[K.B] + r[K.L] + r[K.R]) || 1;
    const x = ((r[K.R] - r[K.L]) / tot) * 2.5, y = ((r[K.F] - r[K.B]) / tot) * 2.5;
    g.fillStyle = `rgba(139,149,171,${(i + 1) / rows.length * 0.6})`;
    g.beginPath(); g.arc(cx + Math.max(-1, Math.min(1, x)) * R, cy - Math.max(-1, Math.min(1, y)) * R, 3, 0, 7); g.fill();
  });
  const last = S.live.at(-1);
  if (last) {
    const x = cx + (last[K.turn] || 0) * R, y = cy - (last[K.speed] || 0) * R;
    g.shadowColor = css("--accent"); g.shadowBlur = 14; g.fillStyle = css("--accent");
    g.beginPath(); g.arc(x, y, 8, 0, 7); g.fill(); g.shadowBlur = 0;
  }
}
let heading = 0, lastT = null;
function drawChair() {
  const [g, w, h] = sizeCanvas($("chair")); g.clearRect(0, 0, w, h);
  const r = S.live.at(-1) || [];
  const lA = r[K.lA] || 0, rA = r[K.rA] || 0, lT = r[K.lT] || 0, rT = r[K.rT] || 0;
  const spin = ((rA - lA) * RPM_MS / TRACK);  // rad/s, positive = left
  if (r[K.t] != null && lastT != null) heading += spin * Math.min(0.2, (r[K.t] - lastT) / 1000);
  lastT = r[K.t] ?? lastT;
  g.save(); g.translate(w / 2, h / 2); g.rotate(-heading * 0.25);  // shown slowed so it stays readable
  g.fillStyle = "#1d2435"; g.strokeStyle = "#3a4560"; g.lineWidth = 2;
  g.beginPath(); g.roundRect(-38, -46, 76, 92, 14); g.fill(); g.stroke();
  g.fillStyle = css("--accent"); g.beginPath(); g.moveTo(0, -60); g.lineTo(-8, -48); g.lineTo(8, -48); g.fill();
  const bar = (x, actual, target, col) => {
    const k = 0.55;  // px per RPM
    g.strokeStyle = "#8b95ab"; g.setLineDash([3, 3]); g.strokeRect(x - 7, -Math.max(0, target) * k, 14, Math.abs(target) * k); g.setLineDash([]);
    g.fillStyle = col; g.fillRect(x - 6, actual > 0 ? -actual * k : 0, 12, Math.abs(actual) * k);
    g.fillStyle = "#e6ebf5"; g.fillRect(x - 9, -3, 18, 6);
  };
  bar(-50, lA, lT, css("--c3")); bar(50, rA, rT, css("--c4"));
  g.restore();
  $("ro-speed").textContent = r.length ? (((lA + rA) / 2) * RPM_MS).toFixed(2) : "—";
  $("ro-spin").textContent = r.length ? Math.round(spin * 57.3) : "—";
  $("ro-ask").textContent = r.length ? (r[K.speed] ?? 0).toFixed(2) : "—";
  $("ro-turn").textContent = r.length ? (r[K.turn] ?? 0).toFixed(2) : "—";
  $("ro-ms").textContent = r.length ? (r[K.t] / 1000).toFixed(1) : "—";
}
function frame() {
  drawSeat(); drawChair();
  drawStrip($("ch-ask"), [{ k: K.speed, color: css("--c1") }, { k: K.turn, color: css("--c2") }], -1, 1);
  drawStrip($("ch-wheels"), [{ k: K.lT, color: css("--c3"), dash: [4, 3], width: 1 }, { k: K.rT, color: css("--c4"), dash: [4, 3], width: 1 },
    { k: K.lA, color: css("--c3") }, { k: K.rA, color: css("--c4") }], -160, 160);
  requestAnimationFrame(frame);
}

// ------------------------------------------------------------------ controls
function mark(c, btn) { post({ kind: "mark", tag: c.tag }); if (btn) { btn.classList.remove("boom"); void btn.offsetWidth; btn.classList.add("boom"); } }
function setup() {
  CALLS.forEach((c, i) => {
    const b = document.createElement("button"); b.className = "call";
    b.innerHTML = `<span class="em">${c.em}</span>${c.label}<small>${i + 1}</small>`;
    b.onclick = () => mark(c, b); $("calls").appendChild(b);
  });
  for (const q of QUICK) { const b = document.createElement("button"); b.textContent = q;
    b.onclick = () => { const t = $("text"); t.value = (t.value ? t.value.trimEnd() + "; " : "") + q; t.focus(); }; $("quick").appendChild(b); }
  const note = async () => { const t = $("text").value.trim(); if (!t) return; await post({ kind: "note", text: t }); $("text").value = ""; };
  const send = async () => { const t = $("text").value.trim(); await post({ kind: "send", text: t }); $("text").value = ""; };
  $("btn-note").onclick = note; $("btn-send").onclick = send;
  $("text").addEventListener("keydown", (e) => {
    if (e.key === "Enter" && (e.ctrlKey || e.metaKey)) { e.preventDefault(); send(); }
    else if (e.key === "Enter" && !e.shiftKey) { e.preventDefault(); note(); }
  });
  $("btn-ride").onclick = () => post({ kind: "ride" });
  $("btn-tap").onclick = () => post({ kind: "tap" });
  $("btn-pull").onclick = () => post({ kind: "pull" });
  $("btn-btpull").onclick = () => post({ kind: "btpull" });
  $("btn-btpull-all").onclick = () => post({ kind: "btpull", all: true });
  $("btn-flash").onclick = () => {
    const s = S.status.staged || {};
    confirmApply({ title: s.what || "staged build", action: { type: "flash", expect: s.expect }, pid: null }, true);
    $("confirm").onclose = () => { if ($("confirm").returnValue === "go") post({ kind: "flash" }); };
  };
  $("rider").onchange = (e) => {
    let v = e.target.value;
    if (v === "__other") { v = prompt("Rider's name?") || ""; }
    if (v) post({ kind: "rider", name: v });
  };
  $("filters").onclick = (e) => { const f = e.target.dataset.f; if (!f) return; filter = f;
    for (const b of $("filters").children) b.classList.toggle("on", b.dataset.f === f); renderFeed(); };
  document.addEventListener("keydown", (e) => {
    if (e.target.matches("textarea, input, select") || $("confirm").open) return;
    const n = +e.key; if (n >= 1 && n <= CALLS.length) { mark(CALLS[n - 1], $("calls").children[n - 1]); }
    else if (e.key === " ") { e.preventDefault(); post({ kind: "mark", tag: "mark" }); }
    else if (e.key === "r" || e.key === "R") post({ kind: "ride" });
    else if (e.key === "n" || e.key === "N") { e.preventDefault(); $("text").focus(); }
  });
}
let toastT;
function toast(msg) { let t = $("toast"); if (!t) { t = document.createElement("div"); t.id = "toast"; document.body.appendChild(t);
  Object.assign(t.style, { position: "fixed", bottom: "20px", left: "50%", transform: "translateX(-50%)", background: "#3a0f18",
    border: "1px solid #ff4d6a", padding: "10px 16px", borderRadius: "10px", zIndex: 20 }); }
  t.textContent = msg; t.hidden = false; clearTimeout(toastT); toastT = setTimeout(() => (t.hidden = true), 4000); }
function renderAll() { renderStatus(); renderFeed(); renderCards(); pending(); }
setup(); connect(); requestAnimationFrame(frame);
