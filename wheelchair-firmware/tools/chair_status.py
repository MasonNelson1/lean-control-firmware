r"""The chair's state on one screen, from the tap log: ALERTS first, then one
line per subsystem. For whoever supervises a live test (a person or Claude):
read this instead of grepping current.csv.

    python -X utf8 tools\chair_status.py                    # the last 30 s of logs/live/current.csv
    python -X utf8 tools\chair_status.py --last 120
    python -X utf8 tools\chair_status.py --since 19:28:00 [--until 19:29:10]
    python -X utf8 tools\chair_status.py --json             # the same as structured data
    python -X utf8 tools\chair_status.py --file logs/live/2026-12-01-182337.csv --since 18:59 --until 19:04:05

Reads only the window plus 5 minutes before it (--context; for the firmware
stamp, the VESC config dump and a bench run that started earlier), found by a
binary search on the timestamps, so a multi-hour log costs the same as a short
one. The window is parsed by chair_sql.load_lines(); events (faults, glitches,
link drops, mode changes, bench runs, VESC writes) come from chair_lines.Tracker,
the same code chair_watch.py uses.

Lines:
  ALERTS    anything abnormal in the window, deduplicated with counts and times
  Link      age of the last line, telemetry rows/s (20 expected), clipped lines, tap reconnects
  Firmware  build stamp, uptime, main-loop rate and max, CAN counters, Bluetooth drops
  Mode      mode/selected, seat, calibration, knobs, profile, recent mode changes
  VESC L/R  status age, bus V, motor/battery current (now, peak), duty, wheel RPM, FET C, fault
  VESC cfg  key settings from the latest DBG VCONF dump, L/R, with differences flagged
  Regen     limit in force against the 8.5 A baseline and why, the setting, what the pack's resting
            voltage allows, read-backs, what the VESCs held at power-on, peak regen, trips (DBG BATT)
  Buttons   presses vs glitches per line, IO counters, longest glitch (DBG BTN firmware)
  Sensors   seat empty/zeroed, load, raw counts, centre of pressure when seated
  IMU       each VESC's raw IMU reading (acceleration, turn rate, roll/pitch in its own axes), its
            rate and age, then the tilt the log-only flip detector works from, IMU state, polls lost
  Drive     commanded vs actual RPM per side, tracking error, stop-guard
  Activity  bench run (step, outcome, bench_report headline), VESC writes, settings
"""

import argparse
import datetime as dt
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import chair_lines as cl  # noqa: E402
import chair_sql  # noqa: E402
import vesc_conf  # noqa: E402

CONTEXT_S = 300
CFG_FIELDS = [  # (short label, field, format)
    ("minERPM", "s_pid_min_erpm", "{:.0f}"), ("kp", "s_pid_kp", "{:.4g}"), ("ki", "s_pid_ki", "{:.4g}"),
    ("kd", "s_pid_kd", "{:.3g}"), ("ramp", "s_pid_ramp_erpms_s", "{:.0f}"),
    ("Imax", "l_current_max", "{:.1f}"), ("Imin", "l_current_min", "{:.1f}"),
    ("Iin+", "l_in_current_max", "{:.1f}"), ("Iin-", "l_in_current_min", "{:.1f}"),
    ("rate1", "can_status_rate_1", "{}"), ("rate2", "can_status_rate_2", "{}"),
    ("msgs1", "can_status_msgs_r1", "{}"), ("msgs2", "can_status_msgs_r2", "{}"),
    ("timeout", "timeout_msec", "{}"), ("tbrake", "timeout_brake_current", "{:.1f}"),
]
CLIP_ALERT = 0.06   # the HC-06 link clips 2-4% of lines all the time


def f1(v, spec=".1f", none="-"):
    if v is None:
        return none
    try:
        return format(float(v), spec)
    except (TypeError, ValueError):   # a line the HC-06 clipped left text in a numeric column
        return none


def q(db, sql, args=()):
    return db.execute(sql, args).fetchall()


def q1(db, sql, args=()):
    r = db.execute(sql, args).fetchone()
    return r if r else None


def span_txt(a, b):
    return cl.clock(a) if b - a < 1 else f"{cl.clock(a)}–{cl.clock(b)}"


def counts(items, top=6):
    """{'a': 3, 'b': 1} -> 'a 3, b 1' (most first)."""
    out = sorted(items.items(), key=lambda kv: -kv[1])
    s = ", ".join(f"{k} ×{v}" for k, v in out[:top])
    return s + (", …" if len(out) > top else "")


# --------------------------------------------------------------------------- alerts

def build_alerts(evs, ctx):
    """Window events -> [(severity, text, data)]; severity 0 = worst."""
    A = []
    by = {}
    for e in evs:
        by.setdefault(e.kind, []).append(e)

    groups = {}
    for e in by.get("fault", []):
        groups.setdefault((e.key, e.data["name"]), []).append(e)
    for (side, name), es in groups.items():
        boot = all(e.data.get("boot") for e in es)
        vin = es[-1].data.get("vin")
        standby = es[-1].data.get("standby")
        note = (f" (on {vin:.1f} V standby: battery off)" if standby else
                " (power-up" + (f", vin {vin:.1f} V" if vin is not None else "") + ")") if boot else (
            f" (vin {vin:.1f} V, I {f1(es[-1].data.get('imot'))} A, ERPM {f1(es[-1].data.get('erpm'), '.0f')})")
        A.append((3 if boot else 0, f"VESC {side} fault {name} ×{len(es)} {span_txt(es[0].t, es[-1].t)}{note}",
                  {"kind": "fault", "side": side, "name": name, "n": len(es), "first": cl.clock(es[0].t),
                   "last": cl.clock(es[-1].t), "boot": boot}))
    for k in ("regen-trip", "regen-reset", "regen-refused", "regen-mismatch", "regen-giveup", "regen-limit",
              "regen-correct"):
        es = by.get(k, [])
        if es:
            d = es[-1].data
            det = " ".join(f"{a}={d[a]}" for a in ("lim", "was", "why", "vin", "iin", "limit", "set", "id", "found", "to",
                                                    "readback") if a in d)
            A.append((0 if k in ("regen-trip", "regen-giveup") else 2 if k == "regen-correct" else 1,
                      f"{k} ×{len(es)} {span_txt(es[0].t, es[-1].t)} {det}".rstrip(),
                      {"kind": k, "n": len(es), "last": cl.clock(es[-1].t), **{a: str(v) for a, v in d.items()}}))
    es = [e for e in by.get("brake", []) if e.data["on"]]
    if es:
        whys = {}
        for e in es:
            whys[e.data["why"]] = whys.get(e.data["why"], 0) + 1
        A.append((1, f"safety brake latched ×{len(es)} {span_txt(es[0].t, es[-1].t)} (why: {counts(whys)})",
                  {"kind": "brake", "n": len(es), "why": whys}))
    # A flip that STOPPED the chair: only from a build with FLIP_STOP_ENABLED true (src/flip_detect.h).
    for e in by.get("flip", []):
        d = e.data
        A.append((0, f"FLIP STOP {cl.clock(e.t)} tilt {f1(d['tilt'], '.0f')}° rate {f1(d['rate'], '.0f')}°/s "
                     f"src {e.key} trig {d['trig']} (L {f1(d['tL'], '.0f')}° R {f1(d['tR'], '.0f')}°, was "
                     f"{d.get('mode') or '?'}): motors off until a LEAN press near level",
                  {"kind": "flip", "t": cl.clock(e.t), "src": e.key, "tilt": d["tilt"], "rate": d["rate"],
                   "trig": d["trig"]}))
    # A flip the log-only detector saw is a would-disarm line (why=flip), alerted with those below.
    es = by.get("imu-disagree", [])
    if es:
        d = es[-1].data
        A.append((1, f"IMUs disagree on tilt ×{len(es)} {span_txt(es[0].t, es[-1].t)} (last L {d.get('tL')}° "
                     f"R {d.get('tR')}°): one VESC IMU may be bad or loose", {"kind": "imu-disagree", "n": len(es)}))
    for side in ("L", "R"):
        es = [e for e in by.get("imu-state", []) if e.key == side and (e.data["to"] in ("x", "z") or
                                                                       (e.data["to"] == "s" and e.data["frm"] == "o"))]
        if es:
            why = {"x": "AHRS disagrees with its accelerometer at rest",
                   "z": "it reads all zeros: the IMU is switched off in that VESC's app config"}.get(
                es[-1].data["to"], "IMU replies stopped")
            A.append((1 if es[-1].data["to"] == "x" else 2,
                      f"IMU {side} left out of the flip check ×{len(es)} {span_txt(es[0].t, es[-1].t)} ({why})",
                      {"kind": "imu-state", "side": side, "n": len(es)}))
    groups = {}
    for e in by.get("sensor-disarm", []):
        groups.setdefault(e.key, []).append(e)
    for k, es in groups.items():
        A.append((1, f"sensor fault disarm {k} ×{len(es)} {span_txt(es[0].t, es[-1].t)} raw={es[-1].data.get('raw')}",
                  {"kind": "sensor-disarm", "what": k, "n": len(es), "raw": es[-1].data.get("raw")}))
    groups = {}
    for e in by.get("would-disarm", []):
        groups.setdefault(e.key, []).append(e)
    for k, es in groups.items():
        A.append((1, f"would-disarm {k}, log-only build: NO disarm ×{len(es)} {span_txt(es[0].t, es[-1].t)} "
                     f"{es[-1].data['detail']}".rstrip(),
                  {"kind": "would-disarm", "what": k, "n": len(es), "raw": es[-1].data.get("raw"),
                   "mode": es[-1].data.get("mode")}))
    for e in by.get("power", []):
        if e.data["changed"]:
            A.append((1 if not e.data["on"] else 2,
                      f"main battery switched {'ON' if e.data['on'] else 'OFF'} at {cl.clock(e.t)} ({e.data['v']:.1f} V)",
                      {"kind": "power", "on": e.data["on"], "t": cl.clock(e.t)}))
    if ctx.get("power") is False:
        A.append((1, "main battery is OFF now (VESCs on ~5 V standby)", {"kind": "power-off-now"}))
    for e in by.get("vesc-silent", []):
        A.append((0, f"VESC {e.key} stopped reporting on CAN at {cl.clock(e.t)}", {"kind": "vesc-silent", "side": e.key}))
    for e in by.get("vesc-back", []):
        A.append((2, f"VESC {e.key} reporting again at {cl.clock(e.t)} after {e.data['secs']:.0f} s",
                  {"kind": "vesc-back", "side": e.key}))
    for side, since in (ctx.get("vesc_silent") or {}).items():
        if since is not None:
            A.append((0, f"VESC {side} NOT REPORTING since {cl.clock(since)}", {"kind": "vesc-silent-now", "side": side}))
    downs = by.get("link-down", [])
    if downs:
        down_s = ctx["link_down_s"]
        A.append((1, f"link dropped ×{len(downs)} {span_txt(downs[0].t, downs[-1].t)}, down {down_s:.0f} s in all"
                     + ("" if ctx["link_up"] is not False else " — STILL DOWN"),
                  {"kind": "link-down", "n": len(downs), "down_s": round(down_s, 1)}))
    for e in by.get("stamp", []):
        if e.data.get("was") and e.data["was"] != e.data["stamp"]:
            A.append((1, f"new firmware {e.data['stamp']} (was {e.data['was']}) at {cl.clock(e.t)}",
                      {"kind": "stamp", "stamp": e.data["stamp"], "was": e.data["was"]}))
    boots = by.get("boot", [])
    if boots:
        A.append((2, f"chair booted ×{len(boots)} {span_txt(boots[0].t, boots[-1].t)}",
                  {"kind": "boot", "n": len(boots), "last": cl.clock(boots[-1].t)}))
    for e in by.get("vwrite", []):
        if not e.data["ok"]:
            A.append((0, f"VESC write {e.key} {e.data['cfg']} FAILED result={e.data['result']} {e.data['why']} "
                         f"({'; '.join(e.data['changes'])}) {cl.clock(e.t)}",
                      {"kind": "vwrite-failed", "side": e.key, "result": e.data["result"]}))
    for e in by.get("vwrite-refused", []):
        A.append((2, f"VESC write {e.key} {e.data['cfg']} refused why={e.data['why']} {cl.clock(e.t)}",
                  {"kind": "vwrite-refused", "why": e.data["why"]}))
    for e in by.get("bench-end", []):
        if e.data.get("abort"):
            A.append((1, f"bench {e.data['outcome']} at {cl.clock(e.t)}",
                      {"kind": "bench-abort", "why": e.data["abort"]}))
    for e in by.get("bench-refused", []):
        A.append((2, f"bench refused why={e.data['why']} {cl.clock(e.t)}", {"kind": "bench-refused"}))
    groups = {}
    for e in by.get("glitch", []):
        groups.setdefault(e.key, []).append(e)
    for line, es in sorted(groups.items(), key=lambda kv: -len(kv[1])):
        steps, bands = {}, {}
        for e in es:
            st = e.data.get("step")
            if st:
                steps[st] = steps.get(st, 0) + 1
            b = cl.speed_band(e.data.get("rpm"))
            bands[b] = bands.get(b, 0) + 1
        curs = [e.data["cur"] for e in es if e.data.get("cur") is not None]
        uss = [e.data["us"] for e in es if e.data.get("us") is not None]
        nb = len(es) - sum(steps.values())
        where = []
        if steps:
            where.append("bench " + counts(steps, 5) + (f", not bench {nb}" if nb else ""))
        where.append("at " + counts({f"{b} RPM": n for b, n in bands.items()}, 5))
        if curs:
            where.append(f"|I|≤{max(curs):.1f} A")
        if uss:
            where.append(f"longest {max(uss):.0f} µs")
        A.append((2, f"{line.upper()} glitches ×{len(es)} {span_txt(es[0].t, es[-1].t)} ({'; '.join(where)})",
                  {"kind": "glitch", "line": line, "n": len(es), "first": cl.clock(es[0].t),
                   "last": cl.clock(es[-1].t), "bench_steps": steps, "rpm_bands": bands,
                   "cur_max": max(curs) if curs else None, "us_max": max(uss) if uss else None}))
    es = by.get("can-txfail", [])
    if es:
        n = sum(e.data["n"] for e in es)
        boot = all((e.data.get("up") or 999) < 90 for e in es)
        A.append((2 if not boot else 3, f"CAN TX failures +{n:.0f} {span_txt(es[0].t, es[-1].t)} "
                                        f"(total {es[-1].data['total']:.0f}{', just after boot' if boot else ''})",
                  {"kind": "can-txfail", "n": n, "total": es[-1].data["total"]}))
    for e in by.get("can-err", [])[-1:]:
        A.append((2, f"CAN error counter {e.key}={e.data['n']:.0f} at {cl.clock(e.t)}", {"kind": "can-err"}))
    es = by.get("bt-drop", [])
    if es:
        A.append((2, f"Teensy dropped {sum(e.data['n'] for e in es):.0f} lines (Bluetooth TX full) "
                     f"{span_txt(es[0].t, es[-1].t)}", {"kind": "bt-drop"}))
    groups = {}
    for e in by.get("stale-vesc", []):
        groups.setdefault(e.key, []).append(e)
    for side, es in sorted(groups.items()):
        ages = [e.data["age"] for e in es]
        never = any(a < 0 for a in ages)
        boot = all(e.data.get("boot") for e in es)
        A.append((3 if boot else 1 if never else 2,
                  f"VESC {side} status stale ×{len(es)} {span_txt(es[0].t, es[-1].t)} "
                  f"({'never heard' if never else f'max {max(ages):.0f} ms'}{', power-up' if boot else ''})",
                  {"kind": "stale-vesc", "side": side, "n": len(es), "max_ms": max(ages)}))
    groups = {}
    for e in by.get("hot", []):
        groups.setdefault(e.key, []).append(e)
    for side, es in sorted(groups.items()):
        A.append((1, f"VESC {side} FET hot: {max(e.data['fetC'] for e in es):.0f} °C {span_txt(es[0].t, es[-1].t)}",
                  {"kind": "hot", "side": side}))
    es = by.get("vbus", [])
    if es:
        vs = [e.data["v"] for e in es]
        boot = all(e.data.get("boot") for e in es)
        A.append((3 if boot else 1, f"bus voltage out of {cl.VBUS_LO:.0f}–{cl.VBUS_HI:.0f} V ×{len(es)}: "
                                    f"{min(vs):.1f}–{max(vs):.1f} V {span_txt(es[0].t, es[-1].t)}"
                                    f"{' (power-up)' if boot else ''}",
                  {"kind": "vbus", "min": min(vs), "max": max(vs), "boot": boot}))
    gaps = by.get("gap", [])
    if gaps:
        A.append((3 if all(e.data.get("boot") for e in gaps) else 2, f"data stalled ×{len(gaps)} (longest {max(e.data['secs'] for e in gaps):.1f} s) "
                     f"{span_txt(gaps[0].t, gaps[-1].t)}", {"kind": "gap", "n": len(gaps)}))
    es = by.get("ctrl-stall", [])
    if es:
        A.append((2, f"control loop stalled ×{len(es)}: tick gap up to {max(e.data['ms'] for e in es):.0f} ms "
                     f"(5 ms normal; loop max {max(e.data.get('loopMax') or 0 for e in es) / 1000:.0f} ms) "
                     f"{span_txt(es[0].t, es[-1].t)}", {"kind": "ctrl-stall", "n": len(es)}))
    for knob in ("spd", "prof"):
        v = (ctx.get("io") or {}).get(knob, "")
        if v.endswith("/F"):
            A.append((1, f"{'speed' if knob == 'spd' else 'profile'} knob FAULT (pos/raw/state {v})",
                      {"kind": "knob-fault", "knob": knob, "value": v}))
    for e in by.get("loop-slow", []):
        A.append((2, f"main loop slowed to {e.data['loops']:.0f}/s (was {e.data['ref']:.0f}/s, max "
                     f"{f1(e.data.get('loopMax'), '.0f')} µs) at {cl.clock(e.t)}", {"kind": "loop-slow"}))
    if ctx["clip_rate"] is not None and ctx["clip_rate"] > CLIP_ALERT:
        A.append((3, f"clipped lines {ctx['clip_rate'] * 100:.1f}% ({ctx['clipped']}/{ctx['lines']})",
                  {"kind": "clipped", "rate": ctx["clip_rate"]}))
    if ctx["age"] is not None and ctx["age"] > 5:
        A.append((0 if ctx["age"] < 3600 else 3, f"no data for {fmt_age(ctx['age'])} (tap running? chair on?)",
                  {"kind": "silent", "age_s": round(ctx["age"], 1)}))
    A.sort(key=lambda a: a[0])
    return A


def regen_alerts(r):
    """Alerts from the 1 Hz DBG BATT rows themselves (an event line can be lost; these come every
    second): the limit in force below or above the baseline, VESCs not holding it, and a VESC
    that powered up without the baseline."""
    A = []
    base, lim = r.get("base"), r.get("limit")
    if base is None or lim is None:
        return A                              # firmware before 2026-12-02
    why, wait = r.get("why") or "?", r.get("wait")
    waiting = f"; waiting for: {wait}" if wait not in (None, "-") else ""
    if r["below_now"]:
        rest = f", pack {r['vrest']:.2f} V at rest" if why == "voltage" and r.get("vrest") else ""
        if why == "trip":
            waiting += '. To raise it (DISARM): chair_config.py set "regen" 5.5, then 8, then 8.5'
        A.append((1 if why in ("voltage", "setting") else 0,
                  f"REGEN LIMIT {lim:.1f} A is BELOW the {base:.1f} A baseline since {r['below_since']} "
                  f"(why={why}{rest}: {cl.REGEN_WHY.get(why, '?')}{waiting})",
                  {"kind": "regen-below", "lim": lim, "base": base, "why": why, "since": r["below_since"]}))
    elif r["below_rows"]:
        A.append((2, f"regen limit was below the {base:.1f} A baseline for {r['below_rows']} s of this window "
                     f"(now {lim:.1f} A)", {"kind": "regen-was-below", "secs": r["below_rows"]}))
    if lim > base + 0.05:
        A.append((2, f"regen limit {lim:.1f} A is above the {base:.1f} A baseline (the setting is {f1(r.get('setting'))} A)",
                  {"kind": "regen-above", "lim": lim, "base": base}))
    if r["unconfirmed_rows"] >= cl.REGEN_UNCONFIRMED_LINES:
        A.append((1, f"regen limit NOT CONFIRMED on the VESCs for {r['unconfirmed_rows']} s: want {lim:.1f} A, "
                     f"read-back L/R {lr(*r['readback'])}{waiting}",
                  {"kind": "regen-unconfirmed", "secs": r["unconfirmed_rows"]}))
    odd = [(side, v) for side, v in zip("LR", r.get("found") or []) if v is not None and v >= 0 and abs(v - base) > 0.05]
    if odd:
        A.append((2, "VESC " + ", ".join(f"{side} held {v:.1f} A" for side, v in odd) + f" when first read, not the "
                     f"{base:.1f} A baseline. If it had just powered up, the baseline is not in its flash; store it "
                     f"(DISARM): python -X utf8 tools\\vesc_set.py set l_in_current_min=-{base:g} --yes",
                  {"kind": "regen-not-stored", "sides": [s for s, _ in odd]}))
    return A


def imu_alerts(im):
    """A VESC IMU that is switched off or not answering now, from the 1 Hz DBG IMUREF line (the
    imu-state event that announced it may be outside the window)."""
    A = []
    for side, st in zip("LR", (im or {}).get("state") or []):
        if st == "z":
            A.append((2, f"VESC {side} IMU reads all zeros: switched off in that VESC's app config (imu type OFF). "
                         f"No DBG IMU lines from it until it is switched on in VESC Tool",
                      {"kind": "imu-off", "side": side}))
        elif st == "s":
            A.append((2, f"VESC {side} IMU is not answering (no reply for 300 ms or more; asked every 2 s meanwhile)",
                      {"kind": "imu-silent", "side": side}))
    return A


def fmt_age(s):
    if s is None:
        return "?"
    if s < 60:
        return f"{s:.1f} s"
    if s < 3600:
        return f"{s / 60:.0f} min"
    return f"{s / 3600:.1f} h"


# --------------------------------------------------------------------------- sections

def vesc_config(span_lines):
    """{side: {field: value}} and the time of the newest dump line, from DBG VCONF in the span."""
    texts = [txt for _, _, txt in span_lines if "DBG VCONF" in txt]
    if not texts:
        return None, None
    last_t = max(t for t, _, txt in span_lines if "DBG VCONF" in txt)
    lines = []
    for txt in texts:
        for seg, whole in cl.split(txt):
            if seg.startswith("DBG VCONF") and whole:
                lines.append(seg)
    try:
        import vesc_set
    except Exception:  # noqa: BLE001
        return None, last_t
    bufs = vesc_conf.dumps_lines(lines)
    out = {}
    for side in ("L", "R"):
        out[side] = {}
        for _, name, _ in CFG_FIELDS:
            f = vesc_set.LAYOUT.get(name)
            key = (vesc_set.IDS[side], 14 if f.kind == "mcconf" else 17)
            val = None
            if key in bufs:
                _, data, got = bufs[key]
                lo, hi = f.off + 1, f.off + 1 + f.len
                if all(i in got for i in range(lo, hi)):
                    val = vesc_set.decode(f, data[lo:hi])
            out[side][name] = val
    return out, last_t


def io_counts(text):
    """Button counters from a DBG IO line: new firmware gl/glMaxUs/pr/bn/bd (per line), old glE/glL."""
    d = cl.kv(text)
    out = {}
    for key in ("gl", "glMaxUs", "pr", "bn", "bd"):
        v = cl.slash(d.get(key), 4)
        if v:
            out[key] = dict(zip(cl.BUTTONS, v))
    v = cl.slash(d.get("glL"), 4)
    if v:
        out["glL"] = dict(zip(cl.BUTTONS, v))
    v = cl.slash(d.get("glE"), 3)
    if v:
        out["glE"] = dict(zip(cl.BUTTONS[:3], v))
    if "bl" in d:
        out["bl"] = cl.fnum(d["bl"])
    return out


def build(args):
    t_start = time.perf_counter()
    path = args.file
    with open(path, "rb") as f:
        f.readline()
        norm = cl.Clock(cl.first_time(f))
    start = norm.parse(args.since) if args.since else None
    end = norm.parse(args.until) if args.until else None
    span = cl.read_span(path, start=start, end=end, last=args.last, context=args.context)
    start, end = span["start"], span["end"]
    if end is None:
        return {"error": f"no lines in {path}"}

    tr = cl.Tracker()
    evs, base, state0 = [], None, None
    win_lines = [span["header"]]
    down_since, link_down_s = None, 0.0
    for t, host, txt in span["lines"]:
        if t >= start and base is None:
            base = dict(tr.stats)
            state0 = {"stamp": tr.stamp, "mode": tr.mode, "link_up": tr.link_up}
            if tr.link_up is False:
                down_since = start
        es = tr.feed(t, txt)
        if t >= start:
            evs += es
            if txt.startswith("TAP "):
                win_lines.append(f"{host},{txt}")
            else:
                for seg, whole in cl.split(txt):
                    if whole:
                        win_lines.append(f"{host},{seg}")
            for e in es:
                if e.kind == "link-down":
                    down_since = e.t
                elif e.kind == "link-up" and down_since is not None:
                    link_down_s += e.t - down_since
                    down_since = None
    if base is None:
        base = dict(tr.stats)
        state0 = {"stamp": tr.stamp, "mode": tr.mode, "link_up": tr.link_up}
    if down_since is not None:
        link_down_s += end - down_since
    st = {k: tr.stats[k] - base[k] for k in tr.stats}
    db = chair_sql.load_lines(win_lines)
    t_parse = time.perf_counter() - t_start

    # Age of the last line: against the wall clock when reading the live log, else against --until.
    last_line = span["last_line"]
    # Live: no --until and the tap wrote the file in the last minute.
    live = args.until is None and time.time() - os.path.getmtime(path) < 60
    age = None
    if live and last_line is not None:
        now = dt.datetime.now()
        now_s = norm(now.hour * 3600 + now.minute * 60 + now.second + now.microsecond / 1e6)
        age = now_s - last_line
        if age < -60 or age > 86400:
            age = None
    win = max(end - start, 1e-6)
    ctx = {"age": age, "link_down_s": link_down_s, "link_up": tr.link_up, "power": tr.power, "io": tr.io,
           "vesc_silent": tr.vesc_silent,
           "clip_rate": st["clipped"] / st["lines"] if st["lines"] else None,
           "clipped": st["clipped"], "lines": st["lines"]}
    alerts = build_alerts(cl.drop_power_down_noise(evs), ctx)

    S = {"window": {"start": cl.clock(start), "end": cl.clock(end), "secs": round(win, 1),
                    "file": os.path.normpath(path), "live": live}}

    # Link
    rows = st["rows"]
    rows_up = win - link_down_s
    last5 = q1(db, "SELECT COUNT(*) FROM t WHERE s >= (SELECT MAX(s) FROM t) - 5")
    S["link"] = {"last_line_age_s": None if age is None else round(age, 2), "rows": rows,
                 "rows_per_s": round(rows / rows_up, 1) if rows_up > 0.5 else None,
                 "rows_per_s_last5": round(last5[0] / 5, 1) if last5 and last5[0] else 0,
                 "clipped": st["clipped"], "lines": st["lines"],
                 "clip_pct": round(100 * ctx["clip_rate"], 2) if ctx["clip_rate"] is not None else None,
                 "reconnects": sum(1 for e in evs if e.kind == "link-up"),
                 "drops": sum(1 for e in evs if e.kind == "link-down"), "down_s": round(link_down_s, 1),
                 "up": tr.link_up}

    # Firmware
    sysr = q1(db, "SELECT up, loops, loopMax, cpuC, canRx, canTxFail, tec, rec, dropLines, ctrlMax FROM sys "
                  "ORDER BY s DESC LIMIT 1")
    sys0 = q1(db, "SELECT canTxFail, dropLines, canRx, s FROM sys ORDER BY s LIMIT 1")
    lmax = q1(db, "SELECT MAX(loopMax), MIN(loops), MAX(ctrlMax) FROM sys")
    boot_txt = q1(db, "SELECT text FROM msg WHERE text LIKE 'DBG BOOT %' ORDER BY s DESC LIMIT 1")
    new = cl.kv(boot_txt[0]).get("new") if boot_txt else None
    S["firmware"] = {
        "stamp": tr.stamp, "new_build": None if new is None else new == "1",
        "stamp_changed_in_window": bool(state0["stamp"] and tr.stamp != state0["stamp"]),
        "uptime_s": sysr[0] if sysr else tr.up, "loops_per_s": sysr[1] if sysr else None,
        "loop_max_us": lmax[0] if lmax else None, "loops_min": lmax[1] if lmax else None,
        "ctrl_max_ms": lmax[2] if lmax else None, "cpu_c": sysr[3] if sysr else None,
        "can_tx_fail": sysr[5] if sysr else None,
        "can_tx_fail_delta": (sysr[5] - sys0[0]) if sysr and sys0 and sysr[5] is not None and sys0[0] is not None
        and sysr[5] >= sys0[0] else None,
        "tec": sysr[6] if sysr else None, "rec": sysr[7] if sysr else None,
        "bt_drop_lines": sysr[8] if sysr else None,
        "boots_in_window": sum(1 for e in evs if e.kind == "boot")}

    # Mode
    row = q1(db, "SELECT mode, leftTargetRPM, rightTargetRPM, leftSmoothedRPM, rightSmoothedRPM, leftActualRPM, "
                 "rightActualRPM, total, userWeight, speed, turn FROM t WHERE mode IN ('DISARM','LEAN','REMOTE','ASSIST') "
                 "ORDER BY s DESC LIMIT 1")
    io = q1(db, "SELECT text FROM msg WHERE text LIKE 'DBG IO %' ORDER BY s DESC LIMIT 1")
    io0 = q1(db, "SELECT text FROM msg WHERE text LIKE 'DBG IO %' ORDER BY s LIMIT 1")
    iod = cl.kv(io[0]) if io else {}
    sens = q1(db, "SELECT seated, calibrated, calActive, railed, seatLoad, rawF, rawB, rawL, rawR, W, layout "
                  "FROM sens ORDER BY s DESC LIMIT 1")
    corner = q1(db, "SELECT neutralX, reachCal, autoZero, emptyF, emptyB, emptyL, emptyR FROM corner "
                    "ORDER BY s DESC LIMIT 1")
    S["mode"] = {
        "mode": row[0] if row else tr.mode, "selected": iod.get("sel") or tr.sel,
        "battery": None if tr.power is None else "on" if tr.power else "off",
        "seated": None if not sens else bool(sens[0]),
        "calibrated": None if not sens else bool(sens[1]), "cal_active": None if not sens else bool(sens[2]),
        "speed_knob": iod.get("spd"), "profile_knob": iod.get("prof"), "profile_active": iod.get("act"),
        "profile_pending": iod.get("pend"),
        "changes": [{"t": cl.clock(e.t), "from": e.data["frm"], "to": e.data["to"], "why": e.data["why"]}
                    for e in evs if e.kind == "mode"]}

    # VESCs
    vesc = {}
    for side, il in (("L", "L"), ("R", "R")):
        v = q1(db, "SELECT age, vin, current, iin, duty, erpm, fetC, motC, age1, s FROM vesc WHERE side=? "
                   "ORDER BY s DESC LIMIT 1", (side,))
        pk = q1(db, "SELECT MAX(ABS(ipk)), MAX(ABS(current)), MIN(iinpk), MAX(iinpk), MAX(fetC), "
                    "MIN(CASE WHEN typeof(vin) IN ('integer','real') AND vin BETWEEN 1 AND 70 THEN vin END), "
                    "MAX(CASE WHEN typeof(vin) IN ('integer','real') AND vin BETWEEN 1 AND 70 THEN vin END) FROM vesc WHERE side=?", (side,))
        mpk = q1(db, f"SELECT MAX(ABS(cur{il})), MIN(iin{il}), MAX(iin{il}), MIN(CASE WHEN typeof(vin{il}) IN ('integer','real') AND vin{il} BETWEEN 1 AND 70 THEN vin{il} END), "
                     f"MAX(CASE WHEN typeof(vin{il}) IN ('integer','real') AND vin{il} BETWEEN 1 AND 70 THEN vin{il} END) FROM motor")
        vv = q1(db, "SELECT fault, faults, lastFault, lost, replies, age FROM vval WHERE side=? ORDER BY s DESC LIMIT 1",
                (side,))
        def nums(*xs):  # a clipped line can leave text in a numeric column
            return [x for x in xs if isinstance(x, (int, float))]
        peak_i = max(nums(pk[0] if pk else None, pk[1] if pk else None, mpk[0] if mpk else None), default=None)
        iin_lo = min(nums(pk[2] if pk else None, mpk[1] if mpk else None), default=None)
        iin_hi = max(nums(pk[3] if pk else None, mpk[2] if mpk else None), default=None)
        vesc[side] = {
            "status_age_ms": (v[8] if v[8] is not None else v[0]) if v else None,
            "vin": v[1] if v else None, "current": v[2] if v else None, "iin": v[3] if v else None,
            "duty": v[4] if v else None,
            "rpm": round(v[5] / cl.ERPM_PER_RPM, 1) if v and v[5] is not None else None,
            "fet_c": v[6] if v else None, "motor_c": v[7] if v and v[7] is not None and v[7] > -50 else None,
            "peak_current": peak_i, "peak_iin_regen": iin_lo, "peak_iin": iin_hi,
            "vin_min": min(nums(pk[5] if pk else None, mpk[3] if mpk else None), default=None),
            "vin_max": max(nums(pk[6] if pk else None, mpk[4] if mpk else None), default=None),
            "fault_now": cl.FAULTS[int(vv[0])] if vv and vv[0] is not None and int(vv[0]) < len(cl.FAULTS) else None,
            "fault_episodes": vv[1] if vv else None, "polls_lost": vv[3] if vv else None,
            "faults_in_window": [f"{e.data['name']}@{cl.clock(e.t)}" for e in evs if e.kind == "fault" and e.key == side]}
    S["vesc"] = vesc
    cfg, cfg_t = vesc_config(span["lines"])
    diffs = []
    if cfg:
        for label, name, _ in CFG_FIELDS:
            a, b = cfg["L"].get(name), cfg["R"].get(name)
            if a is not None and b is not None and abs(a - b) > 1e-6 * max(1, abs(a)):
                diffs.append(label)
    S["vesc_cfg"] = {"dump_at": cl.clock(cfg_t) if cfg_t else None, "values": cfg, "differ": diffs}

    # Regen
    b = q1(db, "SELECT lim, rbL, rbR, trips, s FROM batt ORDER BY s DESC LIMIT 1")
    bp = q1(db, "SELECT MIN(iinMinL), MIN(iinMinR), MAX(vinMaxL), MAX(vinMaxR), MIN(trips), MAX(trips), MIN(vmin2s) "
                "FROM batt")
    # The same line from firmware 2026-12-02 on: baseline, setting, voltage curve, why. NULL before.
    bx = q1(db, "SELECT base, setting, curve, vrest, ok, why, wait, fndL, fndR FROM batt ORDER BY s DESC LIMIT 1")
    rows = q(db, "SELECT host_time, lim, base, ok, why FROM batt WHERE base IS NOT NULL ORDER BY s")
    isnum = lambda x: isinstance(x, (int, float))  # noqa: E731 - a clipped line can leave text in a column
    below = [isnum(x[1]) and isnum(x[2]) and x[1] < x[2] - 0.05 for x in rows]
    streak = 0
    for flag in reversed(below):
        if not flag:
            break
        streak += 1
    bad = 0
    for x in reversed(rows):
        if x[3] != 0 or x[4] == "no-voltage":
            break
        bad += 1
    have = bool(bx) and isnum(bx[0])
    S["regen"] = {
        "base": bx[0] if have else None, "setting": bx[1] if have else None,
        "curve": bx[2] if have and isnum(bx[2]) and bx[2] >= 0 else None,
        "vrest": bx[3] if have and isnum(bx[3]) and bx[3] > 0 else None,
        "confirmed": (bx[4] == 1) if have else None, "why": bx[5] if have else None,
        "wait": bx[6] if have else None, "found": [bx[7], bx[8]] if have else None,
        "below_now": bool(below) and below[-1], "below_rows": sum(below),
        "below_since": (rows[len(rows) - streak][0][:8] if streak < len(rows) else "before " + cl.clock(start))
        if streak else None,
        "unconfirmed_rows": bad,
        "limit": b[0] if b else None, "readback": [b[1], b[2]] if b else None,
        "peak_regen": [bp[0], bp[1]] if b else [vesc["L"]["peak_iin_regen"], vesc["R"]["peak_iin_regen"]],
        "vin_max": max([x for x in (bp[2], bp[3]) if x is not None], default=None) if b else None,
        "vmin2s": bp[6] if b else None,
        "trips_total": b[3] if b else None, "trips_in_window": (bp[5] - bp[4]) if b and bp[4] is not None else 0,
        "source": "DBG BATT" if b else "DBG M/VESC (no DBG BATT in window)",
        "sets": [f"{e.data.get('set')}A id={e.data.get('id')} rb={e.data.get('readback')}" for e in evs
                 if e.kind == "regen-set"]}

    # Buttons
    btn = {}
    for line in cl.BUTTONS:
        btn[line] = {"presses": sum(1 for e in evs if e.kind == "press" and e.key == line),
                     "glitches": sum(1 for e in evs if e.kind == "glitch" and e.key == line),
                     "bounces": sum(1 for e in evs if e.kind == "bounce" and e.key == line)}
    uss = [e.data["us"] for e in evs if e.kind == "glitch" and e.data.get("us") is not None]
    c1, c0 = (io_counts(io[0]) if io else {}), (io_counts(io0[0]) if io0 else {})
    deltas = {}
    for key in ("gl", "pr", "bn", "bd", "glL", "glE"):
        if key in c1 and key in c0:
            dd = {k: c1[key][k] - c0[key].get(k, 0) for k in c1[key]
                  if c1[key][k] is not None and c0[key].get(k) is not None and c1[key][k] - c0[key][k] > 0}
            if dd:
                deltas[key] = dd
    S["buttons"] = {"lines": btn, "longest_glitch_us": max(uss) if uss else None,
                    "glitch_max_us_since_boot": c1.get("glMaxUs"), "io_delta": deltas,
                    "io_kind": "pulses (gl/pr/bn/bd)" if "gl" in c1 else "loop samples (glE/glL)" if "glL" in c1
                    else None,
                    "held": iod.get("btn")}

    # Sensors
    cop = q1(db, "SELECT x, y, dx, dy, total FROM cop WHERE x IS NOT NULL ORDER BY s DESC LIMIT 1")
    jumps = [e for e in evs if e.kind == "cop-jump-live"]
    S["sensors"] = {
        "cop_jump_live": {"n": len(jumps), "last": cl.clock(jumps[-1].t), "raw": jumps[-1].data.get("raw")}
        if jumps else None,
        "seated": None if not sens else bool(sens[0]), "seat_load": sens[4] if sens else None,
        "raw": list(sens[5:9]) if sens else None, "railed": None if not sens else bool(sens[3]),
        "layout": sens[10] if sens else None, "total": row[7] if row else None,
        "empty_zero": (list(corner[3:7]) if corner else None), "auto_zero": bool(corner[2]) if corner else None,
        "reach_cal": bool(corner[1]) if corner else None,
        "cop": {"x": cop[0], "y": cop[1], "dx": cop[2], "dy": cop[3]} if cop and sens and sens[0] else None}

    # IMU: the raw readings (DBG IMU, one row per VESC reading) and the 1 Hz health/tilt line (DBG IMUREF).
    newest = q1(db, "SELECT MAX(s) FROM (SELECT MAX(s) AS s FROM t UNION ALL SELECT MAX(s) FROM msg "
                    "UNION ALL SELECT MAX(s) FROM imu)")
    raw = {}
    for side in ("L", "R"):
        v = q1(db, "SELECT ax, ay, az, gx, gy, gz, roll, pitch, s FROM imu WHERE side=? ORDER BY s DESC LIMIT 1", (side,))
        n = q1(db, "SELECT COUNT(*) FROM imu WHERE side=?", (side,))[0]
        raw[side] = None if not v else {
            "acc": list(v[0:3]), "gyro": list(v[3:6]), "roll": v[6], "pitch": v[7], "lines": n,
            "hz": round(n / rows_up, 1) if rows_up > 0.5 else None,
            "age_s": round(newest[0] - v[8], 2) if newest and newest[0] is not None else None}
    ref = q1(db, "SELECT capL, capR, lostL, lostR, askedL, askedR, errL, errR, tL, tR, stL, stR, trips FROM imuref "
                 "ORDER BY s DESC LIMIT 1")
    ref0 = q1(db, "SELECT lostL, lostR, askedL, askedR FROM imuref ORDER BY s LIMIT 1")
    refx = q1(db, "SELECT MAX(tmaxL), MAX(tmaxR), MAX(rmaxL), MAX(rmaxR) FROM imuref")
    lost = None
    if ref and ref0 and None not in (ref[2], ref[3], ref[4], ref[5], ref0[0], ref0[1], ref0[2], ref0[3]):
        lost = [ref[2] - ref0[0], ref[3] - ref0[1], ref[4] - ref0[2], ref[5] - ref0[3]]
    S["imu"] = None if not (ref or raw["L"] or raw["R"]) else {
        "L": raw["L"], "R": raw["R"],
        "tilt": [ref[8], ref[9]] if ref else None, "state": [ref[10], ref[11]] if ref else None,
        "max_tilt": [refx[0], refx[1]] if ref else None, "max_rate": [refx[2], refx[3]] if ref else None,
        "level_age_s": [ref[0], ref[1]] if ref else None, "ahrs_err": [ref[6], ref[7]] if ref else None,
        "polls_lost_window": [lost[0], lost[1]] if lost else None,
        "polls_window": [lost[2], lost[3]] if lost else None,
        "flips_detected_since_boot": ref[12] if ref else None,
        "would_flip": sum(1 for e in evs if e.kind == "would-disarm" and e.key == "flip"),
        "levels": [f"{cl.clock(e.t)} {e.key} {e.data.get('why', '')}".rstrip() for e in evs if e.kind == "imu-level"]}

    # Drive
    err = q1(db, "SELECT AVG(ABS(leftSmoothedRPM - leftActualRPM)), AVG(ABS(rightSmoothedRPM - rightActualRPM)), "
                 "MAX(ABS(leftActualRPM)), MAX(ABS(rightActualRPM)) FROM t "
                 "WHERE ABS(leftSmoothedRPM) > 1 OR ABS(rightSmoothedRPM) > 1")
    mx = q1(db, "SELECT MAX(ABS(leftActualRPM)), MAX(ABS(rightActualRPM)) FROM t")
    sg = {}
    for e in evs:
        if e.kind == "stop-guard" and e.data.get("on"):
            sg[e.key] = sg.get(e.key, 0) + 1
    S["drive"] = {
        "target": [row[1], row[2]] if row else None, "cmd": [row[3], row[4]] if row else None,
        "actual": [row[5], row[6]] if row else None, "max_actual": list(mx) if mx else None,
        "track_err": [err[0], err[1]] if err and err[0] is not None else None, "stop_guard": sg,
        "speed": row[9] if row else None, "turn": row[10] if row else None}

    # Activity
    act = {"bench": None, "vesc_writes": [], "vesc_reads": 0, "settings": [], "cal": []}
    if tr.bench:
        act["bench"] = {"state": "running", "step": tr.bench["step"], "since": cl.clock(tr.bench["begin"]),
                        "secs": round(end - tr.bench["begin"], 1)}
    elif tr.bench_last:
        bl = tr.bench_last
        act["bench"] = {"state": "finished", "began": cl.clock(bl["begin"]), "ended": cl.clock(bl["end"]),
                        "ago_s": round(end - bl["end"], 1), "headline": cl.headline(bl)}
    for e in evs:
        if e.kind == "vwrite":
            act["vesc_writes"].append({"t": cl.clock(e.t), "side": e.key, "kind": e.data["cfg"],
                                       "result": e.data["result"], "changes": e.data["changes"]})
        elif e.kind == "vread":
            act["vesc_reads"] += 1
        elif e.kind == "settings":
            act["settings"].append(f"{cl.clock(e.t)} {e.key} {e.data['detail']}")
        elif e.kind == "cal":
            act["cal"].append(f"{cl.clock(e.t)} {e.key} {e.data['detail']}".rstrip())
    S["activity"] = act
    alerts = sorted(alerts + regen_alerts(S["regen"]) + imu_alerts(S["imu"]), key=lambda a: a[0])
    S["alerts"] = [dict(severity=a[0], text=a[1], **a[2]) for a in alerts]
    S["timing_s"] = {"parse": round(t_parse, 3), "total": round(time.perf_counter() - t_start, 3),
                     "lines_read": len(span["lines"]), "window_lines": len(win_lines) - 1}
    return S


# --------------------------------------------------------------------------- text

def lr(a, b, spec=".1f"):
    return f"{f1(a, spec)}/{f1(b, spec)}"


def render(S):
    if "error" in S:
        return S["error"]
    w, L = S["window"], []
    L.append(f"CHAIR {w['start']}–{w['end']} ({w['secs']:.0f} s) · {os.path.basename(w['file'])}")
    al = S["alerts"]
    if al:
        L.append(f"ALERTS ({len(al)})")
        for a in al[:14]:
            L.append(f"  {'!!' if a['severity'] == 0 else ' !' if a['severity'] == 1 else '  '} {a['text']}")
        if len(al) > 14:
            L.append(f"   … {len(al) - 14} more (--json)")
    else:
        L.append("ALERTS none")

    k = S["link"]
    age = "—" if k["last_line_age_s"] is None else fmt_age(k["last_line_age_s"]) + " ago"
    L.append(f"Link      last line {age} · {f1(k['rows_per_s'])} rows/s (20 expected; {f1(k['rows_per_s_last5'])} in the "
             f"last 5 s) · clipped {f1(k['clip_pct'], '.1f')}% ({k['clipped']}/{k['lines']}) · "
             f"tap drops {k['drops']}, reconnects {k['reconnects']}"
             + (f", down {k['down_s']:.0f} s" if k["down_s"] else "") + (" · LINK DOWN" if k["up"] is False else ""))

    fw = S["firmware"]
    up = fw["uptime_s"]
    L.append(f"Firmware  {fw['stamp'] or '?'}{' (new build)' if fw['new_build'] else ''}"
             f"{' CHANGED in window' if fw['stamp_changed_in_window'] else ''} · up "
             f"{'?' if up is None else f'{int(up) // 60}m{int(up) % 60:02d}s'} · loop {f1(fw['loops_per_s'], '.0f')}/s"
             f" (min {f1(fw['loops_min'], '.0f')}), max {f1(fw['loop_max_us'], '.0f')} µs, ctrl gap ≤{f1(fw['ctrl_max_ms'], '.0f')} ms"
             f" · CAN txFail {f1(fw['can_tx_fail'], '.0f')} (+{f1(fw['can_tx_fail_delta'], '.0f')}) tec/rec "
             f"{f1(fw['tec'], '.0f')}/{f1(fw['rec'], '.0f')} · BT dropped {f1(fw['bt_drop_lines'], '.0f')} · "
             f"CPU {f1(fw['cpu_c'], '.0f')} °C")

    m = S["mode"]
    seat = "?" if m["seated"] is None else "seated" if m["seated"] else "seat empty"
    cal = "?" if m["calibrated"] is None else ("calibrating" if m["cal_active"] else
                                               "calibrated" if m["calibrated"] else "not calibrated")
    ch = m["changes"]
    chs = ", ".join(f"{c['t']} {c['from'] or '?'}→{c['to']} ({c['why']})" for c in ch[-3:]) if ch else "none"
    if len(ch) > 3:
        chs = f"{len(ch)} changes, last: " + chs
    L.append(f"Mode      {m['mode'] or '?'} (sel {m['selected'] or '?'}) · battery {m['battery'] or '?'} · {seat} · {cal}"
             f" · speed knob {m['speed_knob']}"
             f" · profile {m['profile_active']} (knob {m['profile_knob']}) · changes: {chs}")

    for side in ("L", "R"):
        v = S["vesc"][side]
        flt = v["fault_now"] or "?"
        if v["faults_in_window"]:
            flt += f", window: {', '.join(v['faults_in_window'][-3:])}"
        L.append(f"VESC {side}    status {f1(v['status_age_ms'], '.0f')} ms · {f1(v['vin'])} V "
                 f"({f1(v['vin_min'])}–{f1(v['vin_max'])}) · I {f1(v['current'])} A (peak {f1(v['peak_current'])}) · "
                 f"Iin {f1(v['iin'])} A (peak {f1(v['peak_iin'])}/{f1(v['peak_iin_regen'])}) · duty "
                 f"{f1(v['duty'], '.3f')} · {f1(v['rpm'])} RPM · FET {f1(v['fet_c'], '.0f')} °C · fault {flt}"
                 f" · polls lost {f1(v['polls_lost'], '.0f')}")
    c = S["vesc_cfg"]
    # A side with no dump in the window (a VESC silent with the battery off): show the other alone.
    missing = [s for s in ("L", "R") if c["values"] and all(v is None for v in c["values"][s].values())]
    if c["values"] and len(missing) == 1:
        have = "R" if missing == ["L"] else "L"
        parts = []
        for label, name, spec in CFG_FIELDS:
            v = c["values"][have].get(name)
            parts.append(f"{label} {'?' if v is None else spec.format(v)}")
        L.append(f"VESC cfg  {have} dump {c['dump_at']}: " + " ".join(parts) + f"  [{missing[0]}: no dump in window]")
    elif c["values"]:
        parts, partial = [], False
        for label, name, spec in CFG_FIELDS:
            a, b = c["values"]["L"].get(name), c["values"]["R"].get(name)
            partial |= a is None or b is None
            fa = "?" if a is None else spec.format(a)
            fb = "?" if b is None else spec.format(b)
            parts.append(f"{label} {fa}" if fa == fb else f"{label} {fa}≠{fb}")
        L.append(f"VESC cfg  L/R dump {c['dump_at']}: " + " ".join(parts)
                 + (f"  [L≠R: {', '.join(c['differ'])}]" if c["differ"] else
                    "  [L=R where both known]" if partial else "  [L=R]"))
    else:
        L.append("VESC cfg  no DBG VCONF dump in the last " + f"{CONTEXT_S // 60} min")

    r = S["regen"]
    sets = f" · sets: {'; '.join(r['sets'][-3:])}" if r["sets"] else ""
    if r["limit"] is not None and r["base"] is not None:
        rel = "= baseline" if abs(r["limit"] - r["base"]) <= 0.05 else (
            f"BELOW the {f1(r['base'])} A baseline" if r["limit"] < r["base"] else f"above the {f1(r['base'])} A baseline")
        wait = f", waiting for {r['wait']}" if r["wait"] not in (None, "-") else ""
        L.append(f"Regen     limit {f1(r['limit'])} A {rel} (why={r['why']}{wait}) · setting {f1(r['setting'])} A · pack "
                 f"{f1(r['vrest'], '.2f', '?')} V at rest allows {f1(r['curve'], '.1f', '?')} A · VESCs "
                 f"{'confirmed' if r['confirmed'] else 'NOT CONFIRMED'} (read-back L/R {lr(*r['readback'])}, first read "
                 f"{lr(*r['found'])}) · peak regen L/R {lr(*r['peak_regen'])} A · Vmax {f1(r['vin_max'])} · trips "
                 f"{f1(r['trips_total'], '.0f')} (+{f1(r['trips_in_window'], '.0f')}){sets}")
    elif r["limit"] is not None:
        L.append(f"Regen     limit {f1(r['limit'])} A (read-back L/R {lr(*r['readback'])}) · peak regen L/R "
                 f"{lr(*r['peak_regen'])} A · Vmax {f1(r['vin_max'])} (2 s min {f1(r['vmin2s'])}) · trips "
                 f"{f1(r['trips_total'], '.0f')} (+{f1(r['trips_in_window'], '.0f')}){sets}")
    else:
        L.append(f"Regen     no DBG BATT · peak battery regen L/R {lr(*r['peak_regen'])} A{sets}")

    bt = S["buttons"]
    per = []
    for line in cl.BUTTONS:
        x = bt["lines"][line]
        if x["presses"] or x["glitches"] or x["bounces"]:
            per.append(f"{line} {x['presses']}p/{x['glitches']}g" + (f"/{x['bounces']}b" if x["bounces"] else ""))
    io = "; ".join(f"{k} " + ",".join(f"{ln}+{v:.0f}" for ln, v in d.items()) for k, d in bt["io_delta"].items())
    L.append(f"Buttons   {' · '.join(per) if per else 'no presses or glitches'} (p=press g=glitch)"
             + (f" · IO {bt['io_kind']}: {io}" if io else "")
             + (f" · longest glitch {bt['longest_glitch_us']:.0f} µs" if bt["longest_glitch_us"] else "")
             + (f" · held {bt['held']}" if bt["held"] and bt["held"] != "0000" else ""))

    s = S["sensors"]
    if s["raw"]:
        cop = s["cop"]
        L.append(f"Sensors   {'seated' if s['seated'] else 'empty'} (seat load {f1(s['seat_load'], '.0f')}) · raw "
                 f"{'/'.join(str(int(x)) for x in s['raw'])} · total {f1(s['total'], '.0f')}"
                 f" · empty-plate zero {'/'.join(str(int(x)) for x in s['empty_zero']) if s['empty_zero'] else '?'}"
                 f"{' (auto)' if s['auto_zero'] else ''}{' · RAILED' if s['railed'] else ''}"
                 + (f" · CoP {cop['x']:+.2f}/{cop['y']:+.2f} in, from neutral {f1(cop['dx'], '+.2f')}/"
                    f"{f1(cop['dy'], '+.2f')}" if cop else "") + f" · {s['layout']}")
    else:
        L.append("Sensors   no DBG SENSORS in window")
    j = s["cop_jump_live"]
    if j:
        L[-1] += f" · CoP jumps, all channels live (no disarm) ×{j['n']}, last {j['last']} raw={j['raw']}"

    im = S["imu"]
    if im:
        parts = []
        for side in ("L", "R"):
            x = im[side]
            if not x:
                parts.append(f"{side} no DBG IMU lines")
                continue
            xyz = lambda v, spec: "/".join(format(c, spec) for c in v)  # noqa: E731
            parts.append(f"{side} acc {xyz(x['acc'], '+.3f')} g, gyro {xyz(x['gyro'], '+.1f')} °/s, roll/pitch "
                         f"{x['roll']:+.1f}/{x['pitch']:+.1f}° ({f1(x['hz'])} Hz, {f1(x['age_s'], '.1f', '?')} s ago)")
        tail = ""
        if im["tilt"]:
            names = {"o": "ok", "n": "no level", "s": "STALE", "x": "SUSPECT", "z": "OFF"}
            st = "/".join(names.get(x, str(x)) for x in im["state"])
            lvl = im["level_age_s"]
            lvl_txt = "" if not lvl else ", level " + "/".join(
                "none" if a is None or a < 0 else f"{fmt_age(a)} ago" for a in lvl)
            lost = im["polls_lost_window"]
            tail = (f" · tilt L/R {lr(*im['tilt'])}° (max {lr(*im['max_tilt'])}°, rate max {lr(*im['max_rate'], '.0f')} °/s)"
                    f" · IMUs {st}{lvl_txt}"
                    + (f" · polls lost {lost[0]:.0f}/{lost[1]:.0f} of {im['polls_window'][0]:.0f}/"
                       f"{im['polls_window'][1]:.0f}" if lost else "")
                    + (f" · flip detected (log only, no stop) ×{im['would_flip']}" if im["would_flip"] else "")
                    + (f" · re-levelled {', '.join(im['levels'][-2:])}" if im["levels"] else ""))
        L.append("IMU       " + " | ".join(parts) + tail + " · each VESC's own axes")
    else:
        L.append("IMU       no DBG IMU in window (firmware before 2026-12-02, or the \"VESC IMU log\" setting is OFF)")

    d = S["drive"]
    if d["actual"]:
        te = d["track_err"]
        sg = ", ".join(f"{k} {v}" for k, v in sorted(d["stop_guard"].items())) or "0"
        L.append(f"Drive     cmd L/R {lr(*d['cmd'])} → actual {lr(*d['actual'])} RPM · window max |actual| "
                 f"{lr(*d['max_actual'])} · mean |cmd−actual| while commanded "
                 f"{lr(*te) if te else '—'} · stop-guard {sg}")
    a = S["activity"]
    parts = []
    bn = a["bench"]
    if bn and bn["state"] == "running":
        parts.append(f"BENCH RUNNING step {bn['step']} ({bn['secs']:.0f} s since {bn['since']})")
    elif bn:
        parts.append(f"bench {bn['began']}–{bn['ended']} ({fmt_age(bn['ago_s'])} before window end): {bn['headline']}")
    for wv in a["vesc_writes"][-3:]:
        parts.append(f"VESC write {wv['t']} {wv['side']} {wv['kind']} {wv['result']}: {'; '.join(wv['changes'])}")
    if a["vesc_reads"]:
        parts.append(f"VESC config reads ×{a['vesc_reads']}")
    if a["settings"]:
        parts.append("settings: " + ", ".join(a["settings"][-3:]))
    if a["cal"]:
        parts.append("cal: " + ", ".join(a["cal"][-3:]))
    L.append("Activity  " + (" · ".join(parts) if parts else "nothing (no bench, VESC writes or settings changes)"))
    return "\n".join(L)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--last", type=float, default=30, help="window: the last N seconds of the log (default 30)")
    ap.add_argument("--since", help="window start HH:MM[:SS] (instead of --last)")
    ap.add_argument("--until", help="window end HH:MM[:SS] (default: the end of the log)")
    ap.add_argument("--file", default=os.environ.get("CHAIR_TAP", cl.LIVE))
    ap.add_argument("--context", type=float, default=CONTEXT_S,
                    help=f"seconds read before the window for state (default {CONTEXT_S})")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--timing", action="store_true", help="print how long it took")
    args = ap.parse_args(argv)
    if not os.path.exists(args.file):
        print(f"No tap log at {args.file}. Start the tap: python -X utf8 tools\\chair_tap.py")
        return 1
    S = build(args)
    if args.json:
        print(json.dumps(S, indent=1, default=str))
    else:
        print(render(S))
        if args.timing:
            tm = S["timing_s"]
            print(f"[{tm['total']:.2f} s, {tm['lines_read']} lines read, {tm['window_lines']} in window]")
    return 0


if __name__ == "__main__":
    sys.exit(main())
