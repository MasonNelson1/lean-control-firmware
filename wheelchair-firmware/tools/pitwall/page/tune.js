// LEAN Pit Wall: the Tune panel (auto-tuning lean compensation, docs/AUTO-TUNE-ROUTINE.md)
// and the REMOTE sit-still run. Uses $, esc, post, toast and sizeCanvas from app.js.
// The server runs the search (tools/autotune/engine.py); this file only shows it and sends
// button presses. Every press lands in the history on the server.
"use strict";
let T = null;          // the engine's status
let D = null;          // the REMOTE run's status
let tnGainPicked = null;

function onTune(t) { if (!t) return; T = t; renderTune(); }

const fmt = (v, d = 3) => (v == null || Number.isNaN(v) ? "—" : Number(v).toFixed(d));

function gainByKey(k) { return (T?.gains || []).find((g) => g.key === k); }

function renderTune() {
  const s = T.session, active = s && ["applying", "ready"].includes(s.state);
  // coach
  $("tn-big").textContent = T.coach.big; $("tn-small").textContent = T.coach.small || "";
  $("co-big").textContent = T.coach.big; $("co-small").textContent = T.coach.small || "";
  $("tn-coach").className = "coach " + (s ? s.state : "") + (T.coach.big.startsWith("Holding") ? " holding" : "");
  // the restart / profile banner
  const b = T.banner, bn = $("tn-banner");
  bn.hidden = !b;
  if (b) {
    const rows = b.diff.map((d) => `<li>${esc(d.name)}: rider ${fmt(d.profile)} · chair ${d.now == null ? "unknown" : fmt(d.now)}</li>`).join("");
    bn.innerHTML = `<b>${esc(b.text)}</b><ul>${rows}</ul><button class="primary" id="tn-reapply">Re-apply ${esc(S.status.rider || "")}'s profile</button> <button id="tn-dismiss">Dismiss</button>`;
    $("tn-reapply").onclick = () => post({ kind: "tune-reapply" });
    $("tn-dismiss").onclick = () => post({ kind: "tune-dismiss" });
  }
  // values in force
  const vis = T.gains.filter((g) => g.visible);
  const src = T.in_force_src || {};
  $("tn-inforce").innerHTML = `<span class="hint">On the chair${T.d_build ? " (Option D build)" : T.d_build === false ? "" : " (build unknown: showing 97/123/125)"}:</span> ` +
    vis.map((g) => `<span class="if ${src[g.name] || "unknown"}" title="${esc(g.name)}: ${src[g.name] === "chair" ? "reported by the chair (DBG SET)" : src[g.name] === "written" ? "written and read back from here" : "not known: no DBG SET line on this build, nothing written yet"}">${esc(g.label)} <b>${fmt(T.in_force[g.name])}</b></span>`).join(" ") +
    (T.set_line ? "" : ` <span class="hint">(this build does not print DBG SET: values shown are only what this page wrote)</span>`);
  // gain picker
  const sel = $("tn-gain"), want = tnGainPicked || sel.value || vis[0]?.key;
  const opts = vis.map((g) => `<option value="${g.key}">${esc(g.label)} (${g.id})${g.optional ? " · optional" : ""}</option>`).join("");
  if (sel.dataset.opts !== opts) { sel.innerHTML = opts; sel.dataset.opts = opts; }
  if (want && vis.some((g) => g.key === want)) sel.value = want;
  const g = gainByKey(sel.value);
  if (g) {
    const prof = (T.profiles[S.status.rider] || {}).current?.values || {};
    $("tn-feel").innerHTML = `<div>${esc(g.why)}</div><div><b>Too low:</b> ${esc(g.under)}</div><div><b>Too high:</b> ${esc(g.over)}</div>` +
      `<div class="hint">Move: ${esc({ turn: "held circles", brake: "held stops", launch: "held take-offs", spin: "spins on the spot" }[g.move])}. Firmware limits ${g.lo}..${g.hi}; at most ${g.step} per rep.` +
      `${prof[g.name] != null ? ` ${esc(S.status.rider)}'s saved value: ${fmt(prof[g.name])}.` : ""}${g.residual ? "" : " Tuned on smoothness only (no direction reading)."}</div>`;
  }
  $("tn-setup").hidden = !!active; $("tn-run").hidden = !active;
  if (s) {
    $("tn-switch").textContent = s.mode === "auto" ? "Switch to Propose" : "Switch to Auto";
    $("tn-state").textContent = `${s.label} · ${s.mode} · ${s.state}` + (s.pending != null ? ` · going to ${fmt(s.pending)}` : "");
  }
  $("tn-sway").textContent = T.sway != null ? `Sway sitting still: ${T.sway} in` : "";
  document.querySelector(".tn-chartbox").hidden = !s; $("tn-reps").hidden = !s;
  renderReps(s);
  drawTuneChart(s);
  // profile
  const rider = S.status.rider, p = T.profiles[rider];
  $("tn-profile").innerHTML = !rider ? `<span class="hint">Pick the rider in the top bar.</span>` : !p ? `<span class="hint">${esc(rider)} has no profile yet: Save to rider makes one.</span>` :
    `<b>${esc(rider)}</b>: ` + Object.entries(p.current.values).map(([k, v]) => `${esc(k.replace(" lean compensation", ""))} ${fmt(v)}`).join(" · ") +
    ` <span class="hint">(${esc(p.current.how)}, ${esc((p.current.at || "").replace("T", " "))}; ${p.history.length} earlier set${p.history.length === 1 ? "" : "s"})</span>`;
  const st = s?.search?.status;
  $("tn-save").disabled = !s; $("tn-save").title = st === "converged" ? `Save ${fmt(s.search.result)} as ${rider}'s ${s.name}` : "Only a converged search saves without 'save anyway'";
  // fit
  const f = T.fit;
  if (f) {
    if (f.kind === "arx-turn") $("tn-fit").innerHTML = f.turn != null ? `<b>Turn throw ≈ ${fmt(f.turn, 2)}</b> in per m/s² (range ${fmt(f.lo, 2)} to ${fmt(f.hi, 2)}) from ${esc(f.source || "")}. ${esc(f.why)}` : esc(f.why || "no result");
    else if (f.kind === "still") $("tn-fit").innerHTML = f.ok ? "Sit-still fit: " + Object.values(f.gains).map((g) => `${esc(g.name)} ${fmt(g.fit, 2)} (${fmt(g.lo, 2)} to ${fmt(g.hi, 2)})${g.above_cap ? " ABOVE the cap" : ""}`).join("; ") : esc(f.why);
  }
}

function renderReps(s) {
  const tb = $("tn-reps");
  if (!s || !s.reps.length) { tb.innerHTML = s ? `<tr><td class="hint">No reps scored yet. Each rep shows here a second after it ends.</td></tr>` : ""; return; }
  tb.innerHTML = `<tr><th>#</th><th>value</th><th title="RMS of the steering command in the 1-3 Hz band, x100 (the 0.6 s rocking). For stops: the rebound.">rocking</th><th title="in force minus the body's measured throw: negative = too low, positive = too high">says</th><th>runaway</th><th>next</th></tr>` +
    s.reps.slice().reverse().map((r) => `<tr class="${r.runaway ? "bad" : ""}"><td>${r.n}</td><td>${fmt(r.value)}</td><td>${r.wobble == null ? "—" : (r.wobble * 100).toFixed(1)}</td>` +
      `<td>${r.residual == null ? "—" : r.residual < -(r.floor || 0.02) ? "▲ too low" : r.residual > (r.floor || 0.02) ? "▼ too high" : "● about right"} <span class="hint">${r.residual == null ? "" : fmt(r.residual)}</span></td>` +
      `<td>${r.runaway ? "YES" : r.runaway_checked ? "no" : "—"}</td><td class="hint">${esc(r.decision || "")}</td></tr>`).join("");
}

function drawTuneChart(s) {
  const c = $("tn-chart"), [g, w, h] = sizeCanvas(c); g.clearRect(0, 0, w, h);
  if (!s) return;
  const reps = s.reps, lo = s.lo, hi = Math.min(s.hi, Math.max(0.3, ...reps.map((r) => r.value || 0)) * 1.2);
  const ws = reps.map((r) => r.wobble).filter((v) => v != null), top = Math.max(0.05, ...ws) * 1.15;
  const X = (v) => 30 + ((v - lo) / ((hi - lo) || 1)) * (w - 40), Y = (v) => h - 18 - (v / top) * (h - 30);
  g.strokeStyle = "#232b3d"; g.fillStyle = "#8b95ab"; g.font = "10px sans-serif";
  g.beginPath(); g.moveTo(30, h - 18); g.lineTo(w - 10, h - 18); g.moveTo(30, 8); g.lineTo(30, h - 18); g.stroke();
  for (let k = 0; k <= 4; k++) { const v = lo + (hi - lo) * k / 4; g.fillText(v.toFixed(2), X(v) - 10, h - 5); }
  g.save(); g.translate(10, h / 2 + 20); g.rotate(-Math.PI / 2); g.fillText("rocking", 0, 0); g.restore();
  const now = T.in_force[s.name];
  if (now != null) { g.strokeStyle = css("--accent"); g.setLineDash([4, 3]); g.beginPath(); g.moveTo(X(now), 8); g.lineTo(X(now), h - 18); g.stroke(); g.setLineDash([]); }
  if (s.search.result != null) { g.fillStyle = css("--good"); g.fillText("tuned " + s.search.result.toFixed(3), X(s.search.result) + 4, 16); }
  reps.forEach((r, i) => {
    if (r.value == null || r.wobble == null) return;
    const x = X(r.value), y = Y(r.wobble);
    g.fillStyle = r.runaway ? css("--bad") : i === reps.length - 1 ? css("--accent") : css("--c3");
    g.beginPath(); g.arc(x, y, 5, 0, 7); g.fill();
    if (r.residual != null && Math.abs(r.residual) > (r.floor || 0.02)) {
      const d = r.residual < 0 ? 1 : -1;   // under -> go up (right), over -> go down (left)
      g.strokeStyle = g.fillStyle; g.beginPath(); g.moveTo(x, y); g.lineTo(x + d * 14, y); g.stroke();
      g.beginPath(); g.moveTo(x + d * 14, y); g.lineTo(x + d * 9, y - 3); g.lineTo(x + d * 9, y + 3); g.fill();
    }
  });
}

// ------------------------------------------------------------------ the REMOTE run
let drToken = null, drBeat = null, drHeld = false, drStarted = false, lastSaid = "", lastCount = null;

function onDrive(d) {
  D = d;
  const live = $("dr-live");
  if (!d) { live.hidden = true; return; }
  const running = ["countdown", "running"].includes(d.state);
  live.hidden = !(drToken && (d.state === "armed" || running)) && !running;
  $("dr-count").textContent = d.state === "countdown" ? d.countdown : d.state === "running" ? `${fmt(d.t, 0)} / ${d.duration} s` : "";
  $("dr-say").textContent = d.state === "countdown" ? "Starting in…" : d.state === "running" ? d.say : d.state === "armed" ? "Hold the button to start the countdown." : `${d.state.toUpperCase()}: ${d.why}`;
  $("dr-next").textContent = d.next && running ? `Next: ${d.next}${d.next_in != null ? ` in ${Math.max(0, d.next_in).toFixed(0)} s` : ""}` : "";
  $("dr-stat").textContent = `frames ${d.frames} · max ${d.max_v} m/s, ${d.max_w} rad/s · limits ${d.limits.v} m/s, ${d.limits.a} m/s², ${d.limits.w} rad/s (circles at ${d.limits.circle_v} m/s)${d.fake ? " · FAKE: nothing sent" : ""}`;
  $("dr-hold").classList.toggle("on", drHeld && running);
  if (d.state === "countdown" && d.countdown !== lastCount) { lastCount = d.countdown; say(String(d.countdown)); }
  if (d.state === "running" && d.say && d.say !== lastSaid) { lastSaid = d.say; say(d.say.replace(/^.*?: /, "")); }
  if (["done", "stopped"].includes(d.state)) {
    if (drToken) { say(d.state === "done" ? "Done. Stopped." : "Stopped."); $("dr-msg").textContent = `${d.state}: ${d.why}. Unlock again for another run.`; }
    drToken = null; drStarted = false; release(false);
  }
}

function say(text) {
  if (!$("dr-speak").checked || !window.speechSynthesis) return;
  try { speechSynthesis.cancel(); speechSynthesis.speak(new SpeechSynthesisUtterance(text)); } catch (e) { /* no voice */ }
}

async function drivePost(body) {
  const r = await fetch("/api/drive", { method: "POST", headers: { "X-PitWall": "1", "Content-Type": "application/json" }, body: JSON.stringify(body) });
  return r.json();
}

async function unlock() {
  const checks = [...document.querySelectorAll(".dr-checks input:checked")].map((i) => i.value);
  const r = await drivePost({ kind: "arm", preset: $("dr-preset").value, word: $("dr-word").value, checks });
  $("dr-word").value = "";
  if (r.error) { $("dr-msg").textContent = r.error; toast(r.error); return; }
  drToken = r.token; drStarted = false; lastSaid = ""; lastCount = null;
  $("dr-msg").textContent = "Unlocked for 2 minutes. Hold the button to start.";
  onDrive(r.status);
}

function hold() {
  if (!drToken || drHeld) return;
  drHeld = true;
  const beat = async () => {
    if (!drHeld) return;
    const r = await drivePost({ kind: "beat", token: drToken }).catch(() => ({}));
    if (r.ok && r.state === "armed" && !drStarted && drHeld) {
      drStarted = true;
      const s = await drivePost({ kind: "start", token: drToken });
      if (s.error) { toast(s.error); $("dr-msg").textContent = s.error; release(true); }
    }
  };
  beat(); drBeat = setInterval(beat, 100);
  $("dr-hold").classList.add("on");
}

function release(sendStop = true) {
  const was = drHeld;
  drHeld = false; clearInterval(drBeat); drBeat = null;
  $("dr-hold").classList.remove("on");
  if (sendStop && was && D && ["countdown", "running", "armed"].includes(D.state)) drivePost({ kind: "stop", why: "the button was let go" });
}

// ------------------------------------------------------------------ setup
(function setupTune() {
  const mode = () => document.querySelector("input[name=tn-mode]:checked").value;
  $("tn-gain").onchange = (e) => { tnGainPicked = e.target.value; renderTune(); };
  $("tn-start").onclick = () => {
    const g = gainByKey($("tn-gain").value);
    const m = mode();
    if (m === "auto" && !confirm(`Auto mode writes ${g?.name} by itself after each rep (steps of at most ${g?.step}, inside the firmware's limits). The team and the AI see every write. Start?`)) return;
    post({ kind: "tune-start", key: $("tn-gain").value, mode: m, start_from: $("tn-from").value });
  };
  $("tn-stop").onclick = () => post({ kind: "tune-stop", revert: true });
  $("tn-keep").onclick = () => post({ kind: "tune-stop", revert: false });
  $("tn-switch").onclick = () => post({ kind: "tune-mode", mode: T?.session?.mode === "auto" ? "propose" : "auto" });
  $("tn-still").onclick = () => post({ kind: "tune-still" });
  $("tn-save").onclick = () => post({ kind: "tune-save", force: $("tn-force").checked });
  $("tn-prev").onclick = () => { if (confirm(`Put ${S.status.rider}'s previous set back? (The current one is kept under 'reverted'.)`)) post({ kind: "tune-profile-revert" }); };
  $("tn-fit-live").onclick = () => { $("tn-fit").textContent = "Fitting… (up to a minute)"; post({ kind: "fit-turn", source: "live" }); };
  $("tn-fit-sd").onclick = () => { $("tn-fit").textContent = "Fitting… (up to a minute)"; post({ kind: "fit-turn", source: "sd" }); };
  const big = () => { $("coach-overlay").hidden = !$("coach-overlay").hidden; };
  $("tn-bigbtn").onclick = big; $("co-close").onclick = big;
  // the dead man: pointer (mouse, touch, pen) or the H key, held
  $("dr-arm").onclick = unlock;
  const hb = $("dr-hold");
  hb.addEventListener("pointerdown", (e) => { e.preventDefault(); hb.setPointerCapture(e.pointerId); hold(); });
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) hb.addEventListener(ev, () => release(true));
  hb.addEventListener("contextmenu", (e) => e.preventDefault());
  $("dr-stop").onclick = () => { release(false); drivePost({ kind: "stop", why: "STOP pressed" }); };
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape") { $("coach-overlay").hidden = true; if (drHeld) release(true); }
    if ((e.key === "h" || e.key === "H") && !e.repeat && !e.target.matches("textarea, input, select") && drToken) { e.preventDefault(); hold(); }
  });
  document.addEventListener("keyup", (e) => { if (e.key === "h" || e.key === "H") release(true); });
  window.addEventListener("blur", () => release(true));
  document.addEventListener("visibilitychange", () => { if (document.hidden) release(true); });
})();
