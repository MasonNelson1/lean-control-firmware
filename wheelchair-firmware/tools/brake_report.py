r"""One row per stop: how fast, how far, how hard, what the battery saw, and whether it tripped.

    python -X utf8 tools\brake_report.py                        # live tap (logs/live/current.csv)
    python -X utf8 tools\brake_report.py --since 17:05          # only from 17:05:00 on (faster too)
    python -X utf8 tools\brake_report.py --last 5               # the last 5 minutes
    python -X utf8 tools\brake_report.py --file logs/sessions/2026-11-22-170317.csv.gz --html
    python -X utf8 tools\brake_report.py --html                 # + a chart per stop in ../experiments/
    python -X utf8 tools\brake_report.py --asym                 # only the left/right drag asymmetry (drag_asym.py)

A stop starts when the commanded speed (the CSV's *TargetRPM, mean of both wheels)
falls below the wheel speed and on to near zero (under 0.05 m/s or 10% of the
wheel speed) while the chair is doing at least 0.3 m/s ("cmd" stops), or, with no
such command, when the wheels decelerate from 0.3 m/s to standstill ("whl": a
coast, the safety brake, a fault). t=0 is the moment the command fell below the
wheel speed. It ends at standstill (both wheels under 3 RPM, like the firmware's
SAFETY_BRAKE_STILL_RPM), when the rider asks for speed again (re-lean), at a
telemetry hole, or after 10 s. Stops that start in DISARM are skipped
unless the motors braked (the safety brake does; a chair pushed by hand doesn't;
--all-modes keeps them all), and so are slowdowns the rider re-leaned out of before
the speed fell under 25% of its top, and stops from under 1 m/s, unless
something happened in them (a fault, coast, disarm, trip; --all lists them). The summary's statistics cover stops from >= 1 m/s, grouped by
the battery regen limit in force.

Columns (speeds in the direction of travel; the VESC signs motor current by power, sign(vq*iq) in
mcpwm_foc.c, so braking current is negative going either way):
  v0 L/R   wheel speed at t=0, m/s          top    highest mean speed in the stop
  t5%      s from t=0 to under 5% of top (or standstill, if sooner)    B   spec B: t5% <= 0.5 s
  still    s from t=0 to standstill         dist   metres covered from t=0 (mean of wheels)
  dec      peak/mean deceleration, m/s^2 (mean = top to standstill or end)
  swerve   largest L-R speed difference (m/s) and L-R distance difference (cm, + = left wheel went further)
  Imot     braking motor current per side, A (20 Hz DBG M and the VESC's own 50 Hz peak `ipk`)
  Ibat     battery current per side and both together, A (negative = charging the pack);
           `pin` = a side reached 90% of the regen limit in force (`lim`)
  V        bus voltage min-max in the stop and up to 1.5 s after, and `+jump`: max minus the
           resting voltage before the stop (median of readings with |battery current| < 0.5 A)
  sg       stop-guard engagements per side (DBG EVT stop-guard ... on)
  faults   VESC fault codes that start in the stop or up to 1.5 s after
  then     mode changes (mode DISARM ...), cop-jump / rail-disarm, the safety brake (brake-latch),
           with their time from t=0, and how long the chair rolled in DISARM (no current: a coast)
  TRIP?    battery-protection signature: TRIP when the bus voltage reached 56 V or rose 3 V over
           rest (V), an OVER_VOLTAGE fault (OV) or the firmware's regen-trip event (fw); trip?
           when only a coast of BOTH wheels (each at < 1 A for 0.3 s above 0.5 m/s while braking
           was asked, with no other fault on it) or the log going silent right after the stop points to it.
"""

import argparse
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import drag_asym  # noqa: E402
import drive_log as dl  # noqa: E402

MIN_SPEED = 0.3        # m/s: a stop starts at or above this
NEAR_ZERO = 0.05       # m/s: a command this small (or 10% of the wheel speed) means "stop"
STILL_RPM = 3.0        # both wheels under this = standstill (main.cpp SAFETY_BRAKE_STILL_RPM)
FIVE_PCT = 0.05
SPEC_B_S = 0.5
RELEAN = 0.15          # m/s: a command above the wheel speed and this ends the stop
LOOKBACK_S = 3.0       # the command must have been at/above the wheel speed this recently
MAX_STOP_S = 10.0
MAX_GAP_S = 0.5        # a telemetry hole longer than this ends a stop
AFTER_S = 1.5          # faults and voltage "just after" the stop
COAST_A = 1.0          # |motor current| under this while braking is asked = the VESC let go
COAST_S = 0.3
COAST_SPEED = 0.5      # m/s: a wheel slower than this can sit near 0 A just from the speed PID
COAST_BELOW_RPM = 10   # ...and its command at least this far under its speed (hard braking clamps to -50)
DONE_FRAC = 0.25       # a stop that ends in a re-lean counts once the speed fell under 25% of top
HARD = 1.0             # m/s: the summary's statistics cover stops from at least this
STATE_EVENTS = ("mode", "cop-jump", "rail-disarm", "brake-latch", "regen-trip", "regen-reset", "regen-limit")
TRIP_VIN = 56.0        # VESCs fault at l_max_vin 57 V; a pack at rest sits ~53 V
TRIP_RISE = 3.0        # V over rest; charging at -3..-7.5 A/side moves it ~0.5-1.5 V
REST_IIN = 0.5
PIN_FRAC = 0.9


def contiguous(S, i):
    return 0 < i < len(S) and S[i].seg == S[i - 1].seg and S[i].T - S[i - 1].T <= MAX_GAP_S


def still(x):
    return x.actL is not None and x.actR is not None and abs(x.actL) < STILL_RPM and abs(x.actR) < STILL_RPM


def settled(S, v, j, d):
    """Standstill (or rolling back the other way) at j and on the next 2 ticks: one tick of ~0 RPM
    shows up when the mode changes (court 18:04:34, seat-empty brake latch at 1.6 m/s)."""
    for m in range(j, min(j + 3, len(S))):
        if m > j and not contiguous(S, m):
            break
        if not (still(S[m]) or (v[m] is not None and d * v[m] < 0)):
            return False
    return True


def braking(S, i0, end):
    """The motors pushed back: some motor current over 2 A (a stop in DISARM with none was pushed by hand)."""
    return any(abs(c) > 2.0 for x in S[i0:end + 1] for c in (x.curL, x.curR) if c is not None)


def means(log):
    k = log.circ / 60.0
    v = [None if x.actL is None or x.actR is None else (x.actL + x.actR) / 2 * k for x in log.samples]
    tg = [None if x.tgtL is None or x.tgtR is None else (x.tgtL + x.tgtR) / 2 * k for x in log.samples]
    return v, tg


def follow(log, v, tg, start, d):
    """Index and reason the stop that began at `start` (direction d) ends."""
    S = log.samples
    j = start
    while True:
        if j + 1 >= len(S) or not contiguous(S, j + 1):
            return j, "gap"
        j += 1
        if settled(S, v, j, d):
            return j, "still"
        if S[j].T - S[start].T > MAX_STOP_S:
            return j, "timeout"
        if tg[j] is not None and v[j] is not None and d * tg[j] > max(RELEAN, d * v[j]):
            return j, "re-lean"


def find_stops(log, all_modes=False):
    S = log.samples
    v, tg = means(log)
    stops, skipped = [], 0
    look = int(LOOKBACK_S * 20)
    i = 1
    while i < len(S):
        if v[i] is None or tg[i] is None or abs(v[i]) < MIN_SPEED:
            i += 1
            continue
        d = 1 if v[i] > 0 else -1
        if d * tg[i] > max(NEAR_ZERO, 0.1 * abs(v[i])):
            i += 1
            continue
        # Walk back to where the command fell below the wheel speed.
        k = i
        while k > i - look and contiguous(S, k) and tg[k - 1] is not None and v[k - 1] is not None \
                and d * tg[k - 1] < d * v[k - 1]:
            k -= 1
        if not (contiguous(S, k) and None not in (tg[k - 1], v[k - 1]) and d * tg[k - 1] >= d * v[k - 1]):
            i += 1                     # command was below the speed all along: pushed, or a slow roll-down
            continue
        end, why = follow(log, v, tg, k, d)
        stops.append({"i0": k, "end": end, "why": why, "d": d, "trigger": "cmd"})
        i = max(end, i) + 1            # follow() can end before i (speed changed sign on the way back)
    # Wheels decelerating to standstill without a stop command.
    for i in range(1, len(S)):
        if not (contiguous(S, i) and v[i - 1] is not None and abs(v[i - 1]) > 0
                and settled(S, v, i, 1 if v[i - 1] > 0 else -1) and not still(S[i - 1])):
            continue
        p = i - 1
        while p > i - 160 and contiguous(S, p) and v[p] is not None and abs(v[p]) < MIN_SPEED:
            p -= 1
        if v[p] is None or abs(v[p]) < MIN_SPEED:
            continue
        while contiguous(S, p) and v[p - 1] is not None and abs(v[p - 1]) >= abs(v[p]) - 0.02 and p > i - 200:
            p -= 1
        if any(s["i0"] <= i and s["end"] >= p for s in stops):
            continue
        stops.append({"i0": p, "end": i, "why": "still", "d": 1 if v[p] > 0 else -1, "trigger": "whl"})
    stops.sort(key=lambda s: s["i0"])
    kept = []
    for s in stops:
        if not all_modes and S[s["i0"]].mode == "DISARM" and not braking(S, s["i0"], s["end"]):
            skipped += 1
        else:
            kept.append(s)
    return kept, skipped


def analyse(log, stop, v, vsm):
    S = log.samples
    k = log.circ / 60.0
    i0, end, d = stop["i0"], stop["end"], stop["d"]
    T0 = S[i0].T
    t1 = S[end].T
    idx = range(i0, end + 1)
    u = {j: d * v[j] for j in idx if v[j] is not None}
    topk = max(u, key=u.get)
    top = u[topk]
    r = dict(stop, T0=T0, t1=t1, top=top, mode=S[i0].mode,
             v0L=None if S[i0].actL is None else d * S[i0].actL * k,
             v0R=None if S[i0].actR is None else d * S[i0].actR * k)
    r["still"] = t1 - T0 if stop["why"] == "still" else None
    # Under ~1.9 m/s, 5% of top is below the standstill threshold and the wheel-speed noise: standstill counts.
    r["t5"] = next((S[j].T - T0 for j in idx if j >= topk and j in u and u[j] < FIVE_PCT * top), r["still"])
    dist = dLR = 0.0
    for j in range(i0 + 1, end + 1):
        dt = S[j].T - S[j - 1].T
        if j in u and j - 1 in u:
            dist += (u[j] + u[j - 1]) / 2 * dt
        a, b = S[j], S[j - 1]
        if None not in (a.actL, a.actR, b.actL, b.actR):
            dLR += d * ((a.actL - a.actR) + (b.actL - b.actR)) / 2 * k * dt
    r["dist"], r["dLR"] = dist, dLR * 100
    diffs = [abs(S[j].actL - S[j].actR) * k for j in idx if S[j].actL is not None and S[j].actR is not None]
    r["dvLR"] = max(diffs) if diffs else None
    acc = dl.deriv([S[j].T for j in idx], [None if vsm[j] is None else d * vsm[j] for j in idx])
    decs = [-a for a in acc if a is not None]
    r["dec_pk"] = max(decs) if decs else None
    e = end
    r["dec_mean"] = (top - u[e]) / (S[e].T - S[topk].T) if e in u and S[e].T > S[topk].T else None

    # Currents: 20 Hz DBG M, the 1 Hz per-VESC peaks, and DBG BAT when the firmware sends it.
    w0, w1 = T0, t1 + 0.3
    a, b = log.index_range(w0, w1)
    for side in "LR":
        # STATUS_1 current is signed by power (negative = braking) whichever way the wheel turns.
        cur = [getattr(x, "cur" + side) for x in S[a:b] if getattr(x, "cur" + side) is not None]
        cur += [p[2] for p in log.peaks if p[1] == side and w0 < p[0] <= w1 + 1.0 and p[2] < 0]
        r["imot" + side] = min(cur) if cur else None
        iin = [getattr(x, "iin" + side) for x in S[a:b] if getattr(x, "iin" + side) is not None]
        iin += [p[3] for p in log.peaks if p[1] == side and w0 < p[0] <= w1 + 1.0 and p[3] is not None and p[3] < 0]
        iin += [x[3] for x in log.bat if x[1] == side and w0 <= x[0] <= w1 and x[3] is not None]
        bt = [row[2] if side == "L" else row[3] for row in log.batt if w0 < row[0] <= w1 + 1.0]  # DBG BATT iinMin
        iin += [x for x in bt if x is not None and x < 0]
        r["iin" + side] = min(iin) if iin else None
    tot = [x.iinL + x.iinR for x in S[a:b] if x.iinL is not None and x.iinR is not None]
    if log.bat:
        by_t = {}
        for t, side, _, i_, _ in log.bat:
            if w0 <= t <= w1 and i_ is not None:
                by_t.setdefault(round(t, 2), {})[side] = i_
        tot += [p["L"] + p["R"] for p in by_t.values() if len(p) == 2]
    r["iinT"] = min(tot) if tot else None
    lim = log.limit_at(T0)
    r["lim"] = lim[0] if lim else None
    r["pin"] = bool(r["lim"]) and any(r["iin" + s] is not None and r["iin" + s] <= PIN_FRAC * r["lim"] for s in "LR")

    vs = log.volts_in(T0 - 0.5, t1 + AFTER_S)
    r["vmin"] = min(x[2] for x in vs) if vs else None
    r["vmax"] = max(x[2] for x in vs) if vs else None
    rest = [x[2] for x in log.volts_in(T0 - 60, T0 - 0.2) if x[4] is not None and abs(x[4]) < REST_IIN]
    if not rest:
        rest = [x[2] for x in log.volts_in(T0 - 10, T0 - 0.2)]
    r["vrest"] = statistics.median(rest) if rest else None
    r["jump"] = r["vmax"] - r["vrest"] if r["vmax"] is not None and r["vrest"] is not None else None

    ev = [e for e in log.events if T0 - 0.05 <= e[0] <= t1 + 0.5]
    r["sg"] = {s: sum(1 for e in ev if e[1] == "stop-guard" and e[2].startswith(s + " on")) for s in "LR"}
    r["fw_trip"] = [e for e in log.events if e[1] == "regen-trip" and T0 - 0.5 <= e[0] <= t1 + AFTER_S]
    r["faults"] = [f for f in log.faults if T0 - 0.05 <= f[0] <= t1 + AFTER_S and f[2] != 0]
    # Mode changes, sensor disarms and the safety brake during the stop (a DISARM coasts: zero current).
    r["state"] = [(e[0] - T0, e[1], e[2]) for e in log.events if e[1] in STATE_EVENTS and T0 - 0.3 <= e[0] <= t1 + 0.2
                  and not (e[1] == "brake-latch" and " off" in " " + e[2][:4])]
    r["disarm"] = sum(S[j].T - S[j - 1].T for j in range(i0 + 1, end + 1)
                      if S[j].mode == "DISARM" and j in u and u[j] > MIN_SPEED
                      and all(c is not None and abs(c) < COAST_A for c in (S[j].curL, S[j].curR)))

    # Coast: a wheel's motor current near zero while it rolls and braking is asked.
    r["coast"] = {}
    for side in "LR":
        run = best = 0.0
        for j in range(i0 + 1, end + 1):
            x, p = S[j], S[j - 1]
            act, cmd, cur = getattr(x, "act" + side), getattr(x, "cmd" + side), getattr(x, "cur" + side)
            if None not in (act, cmd, cur) and abs(cur) < COAST_A and d * act * k > COAST_SPEED \
                    and d * cmd < d * act - COAST_BELOW_RPM:
                run += x.T - p.T
                best = max(best, run)
            else:
                run = 0.0
        if best >= COAST_S:
            r["coast"][side] = best
    # Telemetry going silent right after a stop at speed (a pack trip can take the chair down).
    nxt = end + 1
    r["silent"] = (stop["why"] == "gap" and (nxt >= len(S) or S[nxt].T - t1 > 1.0)) and top > 1.0

    why = []
    if (r["vmax"] is not None and r["vmax"] >= TRIP_VIN) or (r["jump"] is not None and r["jump"] >= TRIP_RISE):
        why.append("V")
    if any(f[2] == dl.OVER_VOLTAGE for f in r["faults"]):
        why.append("OV")
    if r["fw_trip"]:
        why.append("fw")
    # A pack trip opens the battery to both VESCs (one bus): both wheels let go. One wheel coasting is a
    # fault or that wheel's controller, listed but not called a trip.
    weak = []
    unexplained = [side for side in r["coast"]
                   if not any(f[1] == side and f[2] != dl.OVER_VOLTAGE for f in r["faults"])]
    if len(unexplained) == 2:
        weak.append("coastLR")
    if r["silent"]:
        weak.append("silent")
    r["trip"] = ("TRIP " + "+".join(why + weak)) if why else ("trip? " + "+".join(weak)) if weak else ""
    r["done"] = stop["why"] == "still" or (end in u and u[end] <= DONE_FRAC * top)
    r["notable"] = bool(r["faults"] or r["trip"] or r["coast"] or r["disarm"] >= 0.1 or r["fw_trip"]
                        or any(e[1] != "mode" for e in r["state"]))
    return r


def f(v, spec=".2f"):
    return dl.fmt(v, spec)


HEAD = ("  #  wall time   mode   trig  lim  v0 L/R m/s  top   t5%   B    still  dist   dec pk/mean  "
        "swerve m/s cm  Imot L/R      Ibat L/R/both       V min-max +jump    sg   faults / TRIP?")


def row(n, r, log):
    b = "-" if r["t5"] is None else ("ok" if r["t5"] <= SPEC_B_S else "MISS")
    pin = " pin" if r["pin"] else ""
    ib = f"{f(r['iinL'], '.1f')}/{f(r['iinR'], '.1f')}/{f(r['iinT'], '.1f')}{pin}"
    v = f"{f(r['vmin'], '.1f')}-{f(r['vmax'], '.1f')} {f(r['jump'], '+.1f')}"
    sg = f"{r['sg']['L']}/{r['sg']['R']}" if any(r["sg"].values()) else "-"
    tail = [f"FAULT {fl[3]} {fl[1]} {fl[0] - r['T0']:+.1f}s" for fl in r["faults"]]
    for t, kind, detail in r["state"]:
        word = detail.split()[0] if detail else ""
        tail.append(f"{kind}{' ' + word if kind in ('mode', 'brake-latch') else ''} {t:+.1f}s")
    if r["disarm"] >= 0.1:
        tail.append(f"coast in DISARM {r['disarm']:.1f}s")
    tail += [f"coast {s} {t:.2f}s" for s, t in r["coast"].items()]
    if r["fw_trip"]:
        tail.append("fw regen-trip")
    if r["trip"]:
        tail.append(r["trip"])
    end = {"still": "", "re-lean": " re-lean", "gap": " gap", "timeout": " timeout"}[r["why"]]
    still_txt = f(r["still"]) if r["still"] is not None else end.strip() or "-"
    return (f"{n:>3}  {log.wall(r['T0'])}  {r['mode'][:6]:<6} {r['trigger']}  {f(r['lim'], '.1f'):>5}  "
            f"{f(r['v0L'])}/{f(r['v0R'])}  {f(r['top']):>4}  {f(r['t5']):>4}  {b:<4} {still_txt:>6}  "
            f"{f(r['dist']):>5}  {f(r['dec_pk'], '.1f'):>4}/{f(r['dec_mean'], '.1f'):<4}   "
            f"{f(r['dvLR'], '.2f'):>4} {f(r['dLR'], '+.0f'):>4}   {f(r['imotL'], '.1f'):>5}/{f(r['imotR'], '.1f'):<5}  "
            f"{ib:<19} {v:<16} {sg:>4}  {'; '.join(tail) or '-'}")


def data_notes(log):
    rates = log.rates()
    notes = []
    sp = rates.get("speed", 0)
    lost = max(0.0, 1 - sp / 20.0)
    tail = f", {lost:.0%} of rows lost on the radio link)" if lost > 0.03 else ")"
    notes.append(f"wheel speed {sp:.0f} Hz (CSV, 20 Hz sent{tail}")
    if log.has_motor:
        notes.append(f"motor + battery current {rates.get('current', 0):.0f} Hz (DBG M, sampled from the VESCs' 50 Hz "
                     "STATUS_1/4) + 1 Hz per-VESC peaks (DBG VESC ipk/iinpk)")
    else:
        notes.append("NO DBG M lines: currents only from 1 Hz DBG VESC peaks")
    if log.bat:
        notes.append(f"DBG BAT battery V/I {rates.get('bat', 0):.1f} Hz per side")
    vr = min(rates.get("voltL", 0), rates.get("voltR", 0))
    notes.append(f"bus voltage {vr:.1f} Hz per side")
    warn = []
    if vr < 10:
        warn.append(f"bus voltage is only {vr:.1f} Hz per side (DBG VESC + DBG VVAL"
                    f"{' + DBG BATT peaks' if log.batt else ''}): a pack-trip spike shorter than "
                    f"{1 / max(vr, 0.1):.1f} s can fall between samples. The OVER_VOLTAGE fault line (DBG VFAULT) "
                    "carries the voltage at the fault, so a real trip still shows up through it.")
    if not log.limits:
        warn.append("no regen limit in the log (no DBG BATT/REGEN, no VESC conf dump): `lim` and `pin` are blank. "
                    "The conf dump comes after boot; run --since earlier or read it with vesc_conf.py.")
    return notes, warn


def maybe(n):
    """'+2?' for weak trip signatures next to the firm TRIP count."""
    return f"+{n}?" if n else ""


def summary(stops, log, skipped, hidden=0):
    out = []
    n_cmd = sum(1 for r in stops if r["trigger"] == "cmd")
    out.append(f"{len(stops)} stops listed ({n_cmd} commanded, {len(stops) - n_cmd} wheel-only)"
               + (f"; {skipped} starting in DISARM skipped (--all-modes)" if skipped else "")
               + (f"; {hidden} more hidden: stops from under {HARD:g} m/s and slowdowns that never got under "
                  f"{DONE_FRAC:.0%} of their speed (--all; lowspeed_report.py covers the slow ones)" if hidden else ""))
    hard = [r for r in stops if r["top"] >= HARD]
    out.append(f"Stops from >= {HARD:g} m/s, by battery regen limit per side:" if hard else
               f"No stops from >= {HARD:g} m/s.")
    groups = {}
    for r in hard:
        groups.setdefault(r["lim"], []).append(r)
    med = lambda xs: statistics.median(xs) if xs else None  # noqa: E731
    out.append("  lim A   n  top m/s  t5% med(min-max)   B ok  still med  dist med  dec pk med  Ibat both min  "
               "Vmax  jump max  pinned  faults  trips")
    for lim in sorted(groups, key=lambda x: (x is None, -(x or 0))):
        g = groups[lim]
        t5 = [r["t5"] for r in g if r["t5"] is not None]
        b_ok = sum(1 for x in t5 if x <= SPEC_B_S)
        rng = f"{f(med(t5))}({f(min(t5) if t5 else None)}-{f(max(t5) if t5 else None)})"
        vmax = [r["vmax"] for r in g if r["vmax"] is not None]
        jumps = [r["jump"] for r in g if r["jump"] is not None]
        ibt = [r["iinT"] for r in g if r["iinT"] is not None]
        out.append(f"  {f(lim, '.1f'):>5} {len(g):>3}  {f(med([r['top'] for r in g])):>7}  {rng:<18} "
                   f"{b_ok:>2}/{len(t5):<2} {f(med([r['still'] for r in g if r['still'] is not None])):>9}  "
                   f"{f(med([r['dist'] for r in g])):>8}  {f(med([r['dec_pk'] for r in g if r['dec_pk']]), '.1f'):>10}  "
                   f"{f(min(ibt) if ibt else None, '.1f'):>13}  {f(max(vmax) if vmax else None, '.1f'):>4}  "
                   f"{f(max(jumps) if jumps else None, '.1f'):>8}  {sum(r['pin'] for r in g):>3}/{len(g):<3} "
                   f"{sum(len(r['faults']) for r in g):>6}  {sum(1 for r in g if r['trip'].startswith('TRIP')):>3}"
                   f"{maybe(sum(1 for r in g if r['trip'].startswith('trip?')))}")
    timed = [r for r in hard if r["t5"] is not None]
    if timed:
        worst = max(timed, key=lambda r: r["t5"])
        out.append(f"Slowest stop from >= 1 m/s: #{stops.index(worst) + 1} at {log.wall(worst['T0'])}, "
                   f"{f(worst['top'])} m/s, t5% {f(worst['t5'])} s, {f(worst['dist'])} m.")
    # Every fault in the log, and which stop it belongs to.
    if log.faults:
        out.append("VESC faults in the log:")
        for fl in log.faults:
            if fl[2] == 0:
                continue
            home = next((n for n, r in enumerate(stops, 1) if r["T0"] - 0.05 <= fl[0] <= r["t1"] + AFTER_S), None)
            where = f"stop #{home}" if home else "not in a stop"
            out.append(f"  {log.wall(fl[0])}  {fl[1]}  {fl[3]:<17} vin={f(fl[4], '.1f')} imot={f(fl[5], '.1f')} "
                       f"iin={f(fl[6], '.1f')}  ({where})")
    return out


# --------------------------------------------------------------------------- HTML

def chart_groups(log, stops):
    S = log.samples
    k = log.circ / 60.0
    groups = []
    for n, r in enumerate(stops, 1):
        T0, d = r["T0"], r["d"]
        w0, w1 = T0 - 1.0, r["t1"] + AFTER_S
        a, b = log.index_range(w0, w1)
        rel = lambda t: round(t - T0, 3)  # noqa: E731
        rnd = lambda v, s=1.0: None if v is None else round(v * s, 3)  # noqa: E731

        def pts(attr, scale=1.0):
            return [[rel(x.T), rnd(getattr(x, attr), scale)] for x in S[a:b]]

        tgt = [[rel(x.T), None if x.tgtL is None or x.tgtR is None else round((x.tgtL + x.tgtR) / 2 * k, 3)]
               for x in S[a:b]]
        speed = [{"name": "Left", "c": "--l", "pts": pts("actL", k)}, {"name": "Right", "c": "--r", "pts": pts("actR", k)},
                 {"name": "Command (mean)", "c": "--n", "dash": "5 4", "pts": tgt}]
        cur = [{"name": "Left", "c": "--l", "pts": pts("curL")}, {"name": "Right", "c": "--r", "pts": pts("curR")}]
        bat = [{"name": "Left", "c": "--l", "pts": pts("iinL")}, {"name": "Right", "c": "--r", "pts": pts("iinR")},
               {"name": "Both", "c": "--n", "w": 1.5,
                "pts": [[rel(x.T), None if x.iinL is None or x.iinR is None else round(x.iinL + x.iinR, 2)] for x in S[a:b]]}]
        if log.bat:
            for side, c in (("L", "--l"), ("R", "--r")):
                bat.append({"name": f"DBG BAT {side}", "c": c, "w": 1, "dash": "2 2",
                            "pts": [[rel(t), i_] for t, s_, _, i_, _ in log.bat if s_ == side and w0 <= t <= w1]})
        if r["lim"] is not None:
            bat.append({"name": "Regen limit / side", "c": "--n", "dash": "6 4", "w": 1,
                        "pts": [[rel(w0), r["lim"]], [rel(w1), r["lim"]]]})
        volt = [{"name": f"{side} ({'/'.join(sorted({v[3] for v in log.volts_in(w0, w1) if v[1] == side}))})",
                 "c": c, "dots": True, "pts": [[rel(v[0]), v[2]] for v in log.volts_in(w0, w1) if v[1] == side]}
                for side, c in (("L", "--l"), ("R", "--r"))]
        marks = [[0, "brake", False]]
        if r["t5"] is not None:
            marks.append([round(r["t5"], 3), "5%", False])
        if r["still"] is not None:
            marks.append([round(r["still"], 3), "still", False])
        for fl in r["faults"]:
            marks.append([rel(fl[0]), f"{fl[3]} {fl[1]}", True])
        for e in log.events:
            if e[1] in ("stop-guard", "regen-trip", "brake-latch") and w0 <= e[0] <= w1 and " off" not in e[2][:6]:
                marks.append([rel(e[0]), f"{e[1]} {e[2].split()[0]}", e[1] == "regen-trip"])
        title = (f"#{n}  {log.wall(T0)}  {r['mode']}  {r['top']:.2f} m/s -> "
                 + (f"still in {r['still']:.2f} s" if r["still"] is not None else r["why"])
                 + (f", {r['dist']:.2f} m" if r["dist"] is not None else ""))
        note = []
        if r["trip"]:
            note.append(f'<span class="flag">{r["trip"]}</span>')
        if r["faults"]:
            note.append('<span class="flag">' + ", ".join(f"{fl[3]} {fl[1]}" for fl in r["faults"]) + "</span>")
        if d < 0:
            note.append("reversing: speeds shown as logged (negative = backwards); currents are negative when braking")
        groups.append({"title": title, "note": " &middot; ".join(note), "x0": rel(w0), "x1": rel(w1), "marks": marks,
                       "panels": [
                           {"title": "Wheel speed (m/s)", "dp": 2, "zero": True, "minSpan": 0.5, "series": speed},
                           {"title": "Motor current (A)", "dp": 1, "zero": True, "minSpan": 5, "series": cur},
                           {"title": "Battery current (A, negative = charging)", "dp": 1, "zero": True, "minSpan": 4,
                            "series": bat},
                           {"title": "Bus voltage (V)", "dp": 1, "zero": False, "minSpan": 2, "series": volt}]})
    return groups


# --------------------------------------------------------------------------- main

def report(log, all_modes=False, show_all=False):
    stops, skipped = find_stops(log, all_modes)
    v, _ = means(log)
    vsm = dl.smooth(v, 2)
    rows = [analyse(log, s, v, vsm) for s in stops]
    shown = [r for r in rows if show_all or r["notable"] or (r["done"] and r["top"] >= HARD)]
    lines = [HEAD] + [row(n, r, log) for n, r in enumerate(shown, 1)]
    return shown, skipped, len(rows) - len(shown), lines


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", default=os.environ.get("CHAIR_TAP", dl.LIVE), help="tap CSV (.csv or .csv.gz)")
    ap.add_argument("--since", help="HH:MM[:SS] wall time to start from")
    ap.add_argument("--last", type=float, help="only the last N minutes")
    ap.add_argument("--html", nargs="?", const="", help="write charts (default ../experiments/brake-<log>.html)")
    ap.add_argument("--all-modes", action="store_true", help="keep stops that start in DISARM")
    ap.add_argument("--all", action="store_true", help="also list slowdowns the rider re-leaned out of")
    ap.add_argument("--asym", action="store_true", help="only the left/right drag asymmetry section (drag_asym.py)")
    ap.add_argument("--circ", type=float, default=dl.CIRC_M, help=f"wheel circumference, m (default {dl.CIRC_M:.4f})")
    args = ap.parse_args(argv)

    if not os.path.exists(args.file):
        print(f"No log at {args.file}")
        return 1
    log = dl.Log(args.file, args.since, args.last, args.circ)
    if not log.samples:
        print(f"No telemetry rows in {args.file}" + (f" after {args.since}" if args.since else ""))
        return 1
    if args.asym:
        print(f"{os.path.basename(args.file)}  {log.wall(log.T[0])}-{log.wall(log.T[-1])}")
        print("\n".join(drag_asym.section(log)))
        return 0
    rows, skipped, hidden, lines = report(log, args.all_modes, args.all)
    span = f"{log.wall(log.T[0])}-{log.wall(log.T[-1])}"
    print(f"{os.path.basename(args.file)}  {span}" + (f"  ({log.boots} boots)" if log.boots > 1 else ""))
    notes, warn = data_notes(log)
    print("Data: " + "; ".join(notes))
    for w in warn:
        print("  NOTE " + w)
    print()
    if not rows:
        print("No stops from >= 0.3 m/s" + (" (DISARM stops skipped: --all-modes)" if skipped else "") + ".")
    else:
        print("\n".join(lines))
    print()
    summ = summary(rows, log, skipped, hidden) + [""] + drag_asym.section(log)
    print("\n".join(summ))
    if args.html is not None and rows:
        path = args.html or dl.default_html("brake", args.file, args.since)
        legend = [("Left", "--l", False), ("Right", "--r", False), ("Command / both / limit", "--n", True)]
        dl.write_page(path, "Brake report",
                      f"{os.path.basename(args.file)}  {span}.  t=0: the command fell below the wheel speed.", legend,
                      ["Data: " + "; ".join(notes)] + warn + [""] + lines + [""] + summ, chart_groups(log, rows))
        print(f"\nCharts: {os.path.abspath(path)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
