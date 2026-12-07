r"""Low-speed feel: creeping, starts from standstill, gentle stops and turning in place.

    python -X utf8 tools\lowspeed_report.py                     # live tap (logs/live/current.csv)
    python -X utf8 tools\lowspeed_report.py --since 17:05       # from 17:05:00 on
    python -X utf8 tools\lowspeed_report.py --last 5            # the last 5 minutes
    python -X utf8 tools\lowspeed_report.py --file logs/sessions/2026-11-22-171917.csv.gz --html
    python -X utf8 tools\lowspeed_report.py --asym              # only the left/right drag asymmetry (drag_asym.py)

Three signals per wheel, all wheel RPM (1 RPM = 0.032 m/s): the rider's target
(CSV *TargetRPM), the command the VESC got after the firmware's smoother, clamp
and stop guard (CSV *SmoothedRPM, "cmd"), and the measured speed ("act"). The
VESC's speed PID does nothing under its min ERPM (300 = 5.2 wheel RPM, the "dead
band"). Only drive modes count (not DISARM).

STARTS (the target leaves zero after 0.5 s at rest, both wheels under 2 RPM, and reaches the dead
band edge within 1.5 s; smaller nudges are only counted):
  kind     fwd / rev / spin (turning in place) / turn
  cmd>db   ms until the smoothed command leaves the dead band (the firmware's part of the delay)
  move     ms until a wheel turns (over 1 RPM)          act>db  ms until a wheel passes 5.2 RPM
  ovs      overshoot over the target's level 1-2.5 s in (only when the target holds steady), %
  jerk     peak |jerk| of the wheel speed in the first 1.5 s, m/s^3
STOPS from under 25 RPM (0.8 m/s; faster ones are brake_report.py's):
  (the target was above 3 RPM in the 0.5 s before and stays at zero 0.3 s; measured while it stays there, up to 2 s)
  v0       wheel speed when the target reached zero, RPM      still  ms until both wheels stay under 1 RPM
  back     largest roll the other way meanwhile, RPM          sg     stop-guard engagements
SEGMENTS (at least 1 s with a target between 0.5 and 15 RPM and both wheels under 20 RPM, split
where the target rests at zero):
  kind     creep (driving slowly) / spin (turning in place: |forward| < 30% of turn) / mixed
  tgt      mean |target| L/R, RPM
  err      RMS(act - target) and RMS(act - cmd) per wheel, RPM: the second is the VESC's own tracking
  lag      delay that best lines act up with target / with cmd, ms (blank when the target barely moves)
  ripple   SD of act around its own 0.5 s average while the target holds steady, RPM (L/R)
  jerk     95th percentile |jerk|, m/s^3
  dead     s with the command outside the dead band but the wheel inside it (stuck), and
           s with the command itself inside it (0.5-5.2 RPM: the VESC is asked for a speed it won't hold)
  spin     turning in place: mean |act| L/R, RPM, and forward drift (cm; should be ~0)
"""

import argparse
import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import drag_asym  # noqa: E402
import drive_log as dl  # noqa: E402

LOW_RPM = 15.0          # target under this = low speed
ZERO_RPM = 0.5          # a target this small is "zero"
STILL_RPM = 2.0         # at rest before a start
MOVE_RPM = 1.0          # a wheel turning
DB = dl.DEADBAND_RPM    # 5.16: VESC s_pid_min_erpm 300
REST_S = 0.5            # target at zero this long before a start
STOP_FROM_RPM = 25.0    # stops faster than this are left to brake_report.py
SEG_ACT_RPM = 20.0      # a segment's wheels stay under this (a low target at speed is braking, not creeping)
STOP_ARM_RPM = 3.0      # a stop needs the target above this in the 0.5 s before it reached zero...
STOP_HOLD_S = 0.3       # ...and at zero for this long (no flicker around ZERO_RPM)
RIPPLE_HALF = 5         # +-5 samples: ripple around a 0.5 s average (court segments last 1-4 s)
MIN_SEG_S = 1.0
MAX_GAP_S = 0.3
STEADY_RPM_S = 5.0      # target changing slower than this = steady (for ripple)
SPIN_FRAC = 0.3
MAX_CHARTS = 40


def drive(x):
    return x.mode != "DISARM"


def contiguous(S, i):
    return 0 < i < len(S) and S[i].seg == S[i - 1].seg and S[i].T - S[i - 1].T <= MAX_GAP_S


def tmax(x):
    return max(abs(x.tgtL), abs(x.tgtR)) if x.tgtL is not None and x.tgtR is not None else None


def amax(x):
    return max(abs(x.actL), abs(x.actR)) if x.actL is not None and x.actR is not None else None


def kind_of(fwd, turn):
    if abs(fwd) < SPIN_FRAC * abs(turn) and abs(turn) >= 1.0:
        return "spin"
    if abs(turn) < SPIN_FRAC * abs(fwd):
        return "fwd" if fwd > 0 else "rev"
    return "turn"


class Wheels:
    """Per-wheel linear speed (m/s), smoothed, with acceleration and jerk, on the sample clock."""

    def __init__(self, log):
        S = log.samples
        k = log.circ / 60.0
        self.T = [x.T for x in S]
        self.jerk = {}
        for side in "LR":
            v = [None if getattr(x, "act" + side) is None else getattr(x, "act" + side) * k for x in S]
            vs = dl.smooth(v, 2)
            a = dl.smooth(dl.deriv(self.T, vs), 1)
            self.jerk[side] = dl.deriv(self.T, a)

    def jerks(self, a, b):
        return [abs(j) for side in "LR" for j in self.jerk[side][a:b] if j is not None]


def at_ms(log):
    """(boot, firmware ms) -> sample, for exact time shifts in the lag search."""
    return {(x.seg, int(x.ms)): x for x in log.samples}


# --------------------------------------------------------------------------- starts and stops

def starts(log, wh, nudges=None):
    """Starts from rest; `nudges` collects the times of starts whose target stayed inside the dead band."""
    S = log.samples
    out = []
    nudges = [] if nudges is None else nudges
    for i in range(1, len(S)):
        x = S[i]
        if not (drive(x) and contiguous(S, i) and tmax(x) is not None and tmax(x) > ZERO_RPM):
            continue
        p = S[i - 1]
        if tmax(p) is None or tmax(p) > ZERO_RPM:
            continue
        j = i - 1
        while j > 0 and contiguous(S, j) and drive(S[j - 1]) and tmax(S[j - 1]) is not None \
                and tmax(S[j - 1]) <= ZERO_RPM and amax(S[j - 1]) is not None and amax(S[j - 1]) < STILL_RPM \
                and x.T - S[j - 1].T <= REST_S + 0.05:
            j -= 1
        if x.T - S[j].T < REST_S - 0.06 or amax(p) is None or amax(p) >= STILL_RPM:
            continue
        T0 = x.T
        end = i
        while end + 1 < len(S) and contiguous(S, end + 1) and S[end + 1].T - T0 <= 3.0 \
                and None not in (S[end + 1].tgtL, S[end + 1].tgtR):
            end += 1
        win = S[i:end + 1]
        first = lambda cond: next((y.T - T0 for y in win if cond(y)), None)  # noqa: E731
        cmd_db = first(lambda y: None not in (y.cmdL, y.cmdR) and max(abs(y.cmdL), abs(y.cmdR)) >= DB)
        move = first(lambda y: amax(y) is not None and amax(y) > MOVE_RPM)
        act_db = first(lambda y: amax(y) is not None and amax(y) >= DB)
        # Overshoot: the target's level 1-2.5 s in, if it held steady there.
        ovs = None
        hold = [y for y in win if 1.0 <= y.T - T0 <= 2.5]
        if len(hold) >= 10:
            for side in "LR":
                lv = [getattr(y, "tgt" + side) for y in hold]
                level = statistics.mean(lv)
                if abs(level) >= 3.0 and max(lv) - min(lv) <= 0.25 * abs(level):
                    peak = max(math_sign(level) * getattr(y, "act" + side) for y in win
                               if getattr(y, "act" + side) is not None)
                    o = (peak - abs(level)) / abs(level) * 100
                    ovs = o if ovs is None else max(ovs, o)
        a, b = i, i + sum(1 for y in win if y.T - T0 <= 1.5)
        early = win[:b - a]
        peak = max(tmax(y) for y in early)
        if peak < DB:
            nudges.append(T0)          # the rider never asked for more than the VESC will hold
            continue
        jk = wh.jerks(a, b)
        tl, tr = statistics.mean(y.tgtL for y in early), statistics.mean(y.tgtR for y in early)
        out.append({"T0": T0, "i0": i, "end": end, "kind": kind_of((tl + tr) / 2, (tl - tr) / 2),
                    "cmd_db": cmd_db, "move": move, "act_db": act_db, "ovs": ovs,
                    "jerk": max(jk) if jk else None, "tgt": peak})
    return out


def math_sign(v):
    return 1.0 if v >= 0 else -1.0


def stops(log, wh):
    S = log.samples
    out = []
    for i in range(1, len(S)):
        x, p = S[i], S[i - 1]
        if not (drive(x) and contiguous(S, i) and tmax(x) is not None and tmax(x) <= ZERO_RPM
                and tmax(p) is not None and tmax(p) > ZERO_RPM):
            continue
        if x.actL is None or x.actR is None or (out and out[-1]["T0"] > x.T - 1.0):
            continue
        armed = False
        j = i - 1
        while j >= 0 and x.T - S[j].T <= 0.5 and (j == i - 1 or contiguous(S, j + 1)):
            if tmax(S[j]) is not None and tmax(S[j]) > STOP_ARM_RPM:
                armed = True
                break
            j -= 1
        held = i
        while held + 1 < len(S) and contiguous(S, held + 1) and tmax(S[held + 1]) is not None \
                and tmax(S[held + 1]) <= ZERO_RPM and S[held + 1].T - x.T <= 2.0:
            held += 1
        if not armed or S[held].T - x.T < STOP_HOLD_S:
            continue
        mean = (x.actL + x.actR) / 2
        v0 = max(abs(x.actL), abs(x.actR))
        if v0 < MOVE_RPM or v0 > STOP_FROM_RPM:
            continue
        T0 = x.T
        end = held                     # while the target stays at zero (up to 2 s)
        win = S[i:end + 1]
        still = None
        for n, y in enumerate(win):
            if all(amax(z) is not None and amax(z) < MOVE_RPM for z in win[n:n + 3]) and n + 3 <= len(win):
                still = y.T - T0
                break
        d = math_sign(mean) if abs(mean) >= 1.0 else None   # spinning down has no forward direction
        back = None
        if d is not None:
            back = max([0.0] + [-d * (y.actL + y.actR) / 2 for y in win if y.actL is not None and y.actR is not None])
        sg = sum(1 for e in log.events if e[1] == "stop-guard" and " on" in e[2][:5] and T0 - 0.2 <= e[0] <= T0 + 2.0)
        jk = wh.jerks(i, end + 1)
        out.append({"T0": T0, "i0": i, "end": end, "v0": (x.actL + x.actR) / 2, "v0L": x.actL, "v0R": x.actR,
                    "still": still, "back": back, "sg": sg, "jerk": max(jk) if jk else None})
    return out


# --------------------------------------------------------------------------- segments

def segments(log):
    S = log.samples
    segs, cur = [], []
    for i, x in enumerate(S):
        t = tmax(x)
        ok = drive(x) and t is not None and ZERO_RPM < t < LOW_RPM and x.actL is not None and x.actR is not None \
            and x.cmdL is not None and x.cmdR is not None and amax(x) < SEG_ACT_RPM
        if ok and cur and not contiguous(S, i):
            segs.append(cur)
            cur = []
        if ok:
            cur.append(i)
        elif cur:
            segs.append(cur)
            cur = []
    if cur:
        segs.append(cur)
    return [s for s in segs if S[s[-1]].T - S[s[0]].T >= MIN_SEG_S]


def rms(xs):
    return math.sqrt(sum(v * v for v in xs) / len(xs)) if xs else None


def lag(log, idx, index, src):
    """Shift (ms) of act after `src` (tgt or cmd) that minimises RMS(act - src), per wheel; None
    when the source barely moves (nothing to line up)."""
    S = log.samples
    res = {}
    for side in "LR":
        srcv = [getattr(S[i], src + side) for i in idx]
        actv = [getattr(S[i], "act" + side) for i in idx]
        if statistics.pstdev(srcv) < 1.0 or statistics.pstdev(actv) < 0.5:   # a wheel that never moved has no lag
            res[side] = None
            continue
        best = None
        for k in range(0, 16):
            errs = []
            for i in idx:
                y = index.get((S[i].seg, int(S[i].ms) + 50 * k))
                if y is not None and getattr(y, "act" + side) is not None:
                    errs.append(getattr(y, "act" + side) - getattr(S[i], src + side))
            if len(errs) >= 0.6 * len(idx):
                e = rms(errs)
                if best is None or e < best[1] - 1e-9:
                    best = (k * 50, e)
        res[side] = best[0] if best else None
    vals = [v for v in res.values() if v is not None]
    return max(vals) if vals else None


def analyse_segment(log, idx, wh, index):
    S = log.samples
    k = log.circ / 60.0
    xs = [S[i] for i in idx]
    T0, T1 = xs[0].T, xs[-1].T
    fwd = statistics.mean((x.tgtL + x.tgtR) / 2 for x in xs)
    turn = statistics.mean((x.tgtL - x.tgtR) / 2 for x in xs)
    kind = kind_of(fwd, turn)
    kind = {"fwd": "creep", "rev": "creep", "turn": "mixed"}.get(kind, kind)
    r = {"T0": T0, "T1": T1, "i0": idx[0], "end": idx[-1], "kind": kind, "dur": T1 - T0}
    for side in "LR":
        r["tgt" + side] = statistics.mean(abs(getattr(x, "tgt" + side)) for x in xs)
        r["errT" + side] = rms([getattr(x, "act" + side) - getattr(x, "tgt" + side) for x in xs])
        r["errC" + side] = rms([getattr(x, "act" + side) - getattr(x, "cmd" + side) for x in xs])
        # Ripple: act around its own centred 1 s average, where the target holds steady.
        act = [getattr(x, "act" + side) for x in xs]
        avg = dl.smooth(act, RIPPLE_HALF)
        tg = [getattr(x, "tgt" + side) for x in xs]
        rate = dl.deriv([x.T for x in xs], dl.smooth(tg, 2))
        resid = [act[n] - avg[n] for n in range(RIPPLE_HALF, len(xs) - RIPPLE_HALF)
                 if rate[n] is not None and abs(rate[n]) < STEADY_RPM_S]
        r["rip" + side] = statistics.pstdev(resid) if len(resid) >= 6 else None
    r["lagT"] = lag(log, idx, index, "tgt")
    r["lagC"] = lag(log, idx, index, "cmd")
    jk = sorted(wh.jerks(idx[0], idx[-1] + 1))
    r["jerk"] = dl.percentile(jk, 95)
    stuck = db_cmd = 0.0
    for n in range(1, len(xs)):
        dt = xs[n].T - xs[n - 1].T
        for side in "LR":
            c, a = abs(getattr(xs[n], "cmd" + side)), abs(getattr(xs[n], "act" + side))
            if c >= DB and a < DB:
                stuck += dt / 2
            if ZERO_RPM <= c < DB:
                db_cmd += dt / 2
    r["stuck"], r["dbcmd"] = stuck, db_cmd
    if kind == "spin":
        r["spinL"] = statistics.mean(abs(x.actL) for x in xs)
        r["spinR"] = statistics.mean(abs(x.actR) for x in xs)
        r["drift"] = sum((xs[n].actL + xs[n].actR + xs[n - 1].actL + xs[n - 1].actR) / 4 * k * (xs[n].T - xs[n - 1].T)
                         for n in range(1, len(xs))) * 100
    return r


# --------------------------------------------------------------------------- output

f = dl.fmt


def ms(v):
    return "-" if v is None else f"{v * 1000:.0f}"


def tables(log, st, sp, sg):
    lines = []
    lines.append(f"STARTS ({len(st)})")
    lines.append("  #  wall time   kind  tgt   cmd>db  move  act>db   ovs%   jerk")
    for n, r in enumerate(st, 1):
        lines.append(f"{n:>3}  {log.wall(r['T0'])}  {r['kind']:<5} {r['tgt']:>4.1f}  {ms(r['cmd_db']):>6}  {ms(r['move']):>4}  "
                     f"{ms(r['act_db']):>6}  {f(r['ovs'], '.0f'):>5}  {f(r['jerk'], '.1f'):>5}")
    lines.append("")
    lines.append(f"STOPS from under {STOP_FROM_RPM:g} RPM ({len(sp)})")
    lines.append("  #  wall time   v0 L/R RPM    still  back   sg   jerk")
    for n, r in enumerate(sp, 1):
        lines.append(f"{n:>3}  {log.wall(r['T0'])}  {r['v0L']:>5.1f}/{r['v0R']:<5.1f}  {ms(r['still']):>6}  "
                     f"{f(r['back'], '.1f'):>4}  {r['sg']:>3}  {f(r['jerk'], '.1f'):>5}")
    lines.append("")
    lines.append(f"SEGMENTS with a target under {LOW_RPM:g} RPM ({len(sg)})")
    lines.append("  #  wall time   kind     dur  tgt L/R    err tgt L/R  err cmd L/R  lag tgt/cmd  ripple L/R  "
                 "jerk  dead stuck/cmd  spin L/R drift")
    for n, r in enumerate(sg, 1):
        spin = (f"{r['spinL']:.1f}/{r['spinR']:.1f} {r['drift']:+.0f}cm" if r["kind"] == "spin" else "-")
        lines.append(f"{n:>3}  {log.wall(r['T0'])}  {r['kind']:<6} {r['dur']:>4.1f}  {r['tgtL']:>4.1f}/{r['tgtR']:<4.1f}  "
                     f"{f(r['errTL'], '.1f'):>4}/{f(r['errTR'], '.1f'):<4}    {f(r['errCL'], '.1f'):>4}/{f(r['errCR'], '.1f'):<4}  "
                     f"{f(r['lagT'], '.0f'):>4}/{f(r['lagC'], '.0f'):<4}    {f(r['ripL'], '.2f'):>4}/{f(r['ripR'], '.2f'):<4}  "
                     f"{f(r['jerk'], '.1f'):>5}  {r['stuck']:>4.1f}/{r['dbcmd']:<4.1f}      {spin}")
    return lines


def ripple(r):
    vals = [v for v in (r["ripL"], r["ripR"]) if v is not None]
    return max(vals) if vals else None


def med(xs):
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else None


def summary(st, sp, sg, nudges=0):
    out = ["SUMMARY (medians)"]
    if nudges:
        out.append(f"  {nudges} nudges from rest whose target stayed under {DB:.1f} RPM (inside the VESC dead band)")
    if st:
        never = sum(1 for r in st if r["move"] is None)
        out.append(f"  starts {len(st)}: command out of dead band {ms(med(r['cmd_db'] for r in st))} ms, first motion "
                   f"{ms(med(r['move'] for r in st))} ms, past 5.2 RPM {ms(med(r['act_db'] for r in st))} ms, "
                   f"overshoot {f(med(r['ovs'] for r in st), '.0f')}%, peak jerk {f(med(r['jerk'] for r in st), '.1f')} m/s^3"
                   + (f"; {never} never moved within 3 s" if never else ""))
    if sp:
        out.append(f"  stops {len(sp)}: to still {ms(med(r['still'] for r in sp))} ms "
                   f"({sum(1 for r in sp if r['still'] is None)} not still within 2 s), roll-back "
                   f"{f(med(r['back'] for r in sp), '.1f')} RPM (max {f(max((r['back'] or 0) for r in sp), '.1f')}), "
                   f"stop guard in {sum(1 for r in sp if r['sg'])}")
    for kind in ("creep", "spin", "mixed"):
        g = [r for r in sg if r["kind"] == kind]
        if not g:
            continue
        tot = sum(r["dur"] for r in g)
        line = (f"  {kind} {len(g)} ({tot:.0f} s): error vs target {f(med(max(r['errTL'], r['errTR']) for r in g), '.1f')} RPM, "
                f"vs command {f(med(max(r['errCL'], r['errCR']) for r in g), '.1f')} RPM, lag "
                f"{f(med(r['lagT'] for r in g), '.0f')}/{f(med(r['lagC'] for r in g), '.0f')} ms, ripple "
                f"{f(med(ripple(r) for r in g), '.2f')} RPM, jerk p95 "
                f"{f(med(r['jerk'] for r in g), '.1f')} m/s^3, stuck in dead band {sum(r['stuck'] for r in g):.1f} s "
                f"({sum(r['stuck'] for r in g) / tot:.0%}), command in it {sum(r['dbcmd'] for r in g):.1f} s")
        if kind == "spin":
            ratio = [r["spinL"] / r["spinR"] for r in g if r["spinR"] > 0.5]
            line += (f", L/R speed ratio {f(med(ratio), '.2f')}, drift {f(med(abs(r['drift']) for r in g), '.0f')} cm")
        out.append(line)
    return out


def chart_groups(log, st, sp, sg):
    S = log.samples
    picks = [("Start", r, r["T0"] - 0.5, r["T0"] + 3.0) for r in st] + \
            [("Stop", r, r["T0"] - 1.0, r["T0"] + 2.0) for r in sp] + \
            [("Segment " + r["kind"], r, r["T0"] - 0.5, r["T1"] + 0.5) for r in sg]
    picks.sort(key=lambda p: p[1]["T0"])
    groups = []
    for name, r, w0, w1 in picks[:MAX_CHARTS]:
        a, b = log.index_range(w0, w1)
        T0 = r["T0"]
        pts = lambda attr: [[round(x.T - T0, 3), getattr(x, attr)] for x in S[a:b]]  # noqa: E731
        groups.append({
            "title": f"{name}  {log.wall(T0)}", "note": "", "x0": round(w0 - T0, 3), "x1": round(w1 - T0, 3),
            "marks": [[0, name.split()[0].lower(), False]],
            "panels": [
                {"title": "Left wheel (RPM): target, command, actual", "dp": 1, "zero": True, "minSpan": 2 * DB,
                 "series": [{"name": "target", "c": "--n", "dash": "5 4", "pts": pts("tgtL")},
                            {"name": "cmd", "c": "--n", "w": 1, "pts": pts("cmdL")},
                            {"name": "act", "c": "--l", "pts": pts("actL")}]},
                {"title": "Right wheel (RPM): target, command, actual", "dp": 1, "zero": True, "minSpan": 2 * DB,
                 "series": [{"name": "target", "c": "--n", "dash": "5 4", "pts": pts("tgtR")},
                            {"name": "cmd", "c": "--n", "w": 1, "pts": pts("cmdR")},
                            {"name": "act", "c": "--r", "pts": pts("actR")}]},
                {"title": "Motor current (A)", "dp": 1, "zero": True, "minSpan": 2,
                 "series": [{"name": "Left", "c": "--l", "pts": pts("curL")},
                            {"name": "Right", "c": "--r", "pts": pts("curR")}]}]})
    return groups


def report(log):
    wh = Wheels(log)
    index = at_ms(log)
    nudges = []
    st, sp = starts(log, wh, nudges), stops(log, wh)
    sg = [analyse_segment(log, idx, wh, index) for idx in segments(log)]
    return st, sp, sg, len(nudges)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", default=os.environ.get("CHAIR_TAP", dl.LIVE), help="tap CSV (.csv or .csv.gz)")
    ap.add_argument("--since", help="HH:MM[:SS] wall time to start from")
    ap.add_argument("--last", type=float, help="only the last N minutes")
    ap.add_argument("--html", nargs="?", const="", help="write charts (default ../experiments/lowspeed-<log>.html)")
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
    st, sp, sg, nudges = report(log)
    span = f"{log.wall(log.T[0])}-{log.wall(log.T[-1])}"
    rate = log.rates().get("speed", 0)
    head = [f"{os.path.basename(args.file)}  {span}",
            f"Data: target/command/actual RPM at {rate:.0f} Hz (20 Hz sent"
            + (f", {1 - rate / 20:.0%} of rows lost on the radio link" if rate < 19.4 else "") + "); "
            f"dead band {DB:.2f} wheel RPM (VESC min ERPM {dl.MIN_ERPM}). Jerk from 20 Hz speed is noisy: "
            "compare runs with each other, not with a comfort limit."]
    lines = tables(log, st, sp, sg)
    summ = summary(st, sp, sg, nudges) + [""] + drag_asym.section(log)
    print("\n".join(head))
    print()
    print("\n".join(lines))
    print()
    print("\n".join(summ))
    if args.html is not None and (st or sp or sg):
        path = args.html or dl.default_html("lowspeed", args.file, args.since)
        groups = chart_groups(log, st, sp, sg)
        sub = f"{os.path.basename(args.file)}  {span}" + (f"  (first {MAX_CHARTS} of {len(st) + len(sp) + len(sg)} charted; "
                                                          "use --since/--last)" if len(st) + len(sp) + len(sg) > MAX_CHARTS else "")
        dl.write_page(path, "Low-speed report", sub, [("Left actual", "--l", False), ("Right actual", "--r", False),
                                                      ("Target (dashed) / command", "--n", True)],
                      head + [""] + lines + [""] + summ, groups)
        print(f"\nCharts: {os.path.abspath(path)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
