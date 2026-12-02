r"""Left/right drag asymmetry: does one motor draw more current than the other at the same steady speed?

    python -X utf8 tools\drag_asym.py                           # live tap (logs/live/current.csv)
    python -X utf8 tools\drag_asym.py --since 18:50
    python -X utf8 tools\drag_asym.py --file logs/sessions/2026-11-22-171917.csv.gz
(brake_report.py and lowspeed_report.py print the same section at the end; --asym prints only it.)

Uses only STEADY samples (20 Hz CSV speed + DBG M motor current):
  - both wheels turning the same way at 5 RPM or more, within 10% of each other (no turning);
  - each wheel's acceleration under 10 RPM/s (no starts, stops or speed changes);
  - in a run of at least 0.5 s of such samples, minus its first 0.2 s (the current settles after the speed).
Motor current is the VESC's STATUS_1 value, signed by power (sign(vq*iq) in mcpwm_foc.c): driving is
positive whichever way the wheel turns, so forward and reverse holds compare directly.
Samples are split by context, because they mean different things:
  bench    inside a wheels-off bench test (DBG BENCH begin .. done/abort): pure drivetrain drag
  driving  any drive mode: drag plus the rider's weight split, camber and slope
  disarm   DISARM outside a bench run (rare: wheels pushed with the VESCs holding speed)
and binned by wheel speed: 5-12, 12-24, 24-45, 45-75, 75+ RPM (each bench hold, 8/15/30/60/90 RPM,
sits in the middle of one bin rather than on an edge).
Per bin: samples, mean current L/R, left's excess (L/R - 1) and a 95% interval from a block
bootstrap over 1 s blocks (20 Hz samples next to each other are not independent). Bins where both
sides average under 0.3 A are marked: too little current to compare.
Headline per context: "left draws X% more (n=..)". When the interval spans 0 the claim is not shown.
With DBG BENCH sum lines in the log, the firmware's own 200 Hz per-step means are listed to compare.
"""

import argparse
import os
import random
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import drive_log as dl  # noqa: E402

MIN_RPM = 5.0
MATCH = 0.10            # wheel speeds within 10% of their mean
ACC_MAX = 10.0          # RPM/s per wheel
MIN_RUN = 10            # samples (0.5 s)
SETTLE = 4              # samples dropped at the start of a run
BINS = [(5, 12), (12, 24), (24, 45), (45, 75), (75, None)]
MIN_A = 0.3
BLOCK = 20              # samples per bootstrap block (1 s)
BOOT = 1000
BENCH = re.compile(r"^DBG BENCH (\d+) (begin|done|abort|released|refused)\b")
BENCH_SUM = re.compile(r"^DBG BENCH (\d+) step=(\S+) sum set=(\S+) .*?iL=(\S+) .*?rpmL=(\S+) .*?okL=(\d) "
                       r"iR=(\S+) .*?rpmR=(\S+) .*?okR=(\d)")


def bench_windows(log):
    """[(T0, T1)] of bench runs (a run without an end line counts for 90 s)."""
    out, start = [], None
    for s, text in log.db.execute("SELECT s, text FROM msg WHERE text LIKE 'DBG BENCH%' ORDER BY s"):
        m = BENCH.match(text)
        if not m:
            continue
        T = log.ms_to_T(float(m[1]), s)
        T = s if T is None else T
        if m[2] == "begin":
            if start is not None:
                out.append((start, T))
            start = T
        elif start is not None:
            out.append((start, T))
            start = None
    if start is not None:
        out.append((start, start + 90))
    return out


def bench_steps(log):
    """Firmware's own per-step means: (wall, step, set, iL, iR, rpmL, rpmR) for steps both sides reached."""
    out = []
    for s, text in log.db.execute("SELECT s, text FROM msg WHERE text LIKE 'DBG BENCH % sum %' ORDER BY s"):
        m = BENCH_SUM.match(text)
        if not m or m[6] != "1" or m[9] != "1":
            continue
        try:
            vals = [float(m[i]) for i in (3, 4, 5, 7, 8)]
        except ValueError:
            continue
        out.append((log.wall(s), m[2], vals[0], vals[1], vals[3], vals[2], vals[4]))
    return out


def steady(log):
    """Steady samples: list of (context, run id, |rpm|, iL, iR); currents positive = driving."""
    S = log.samples
    T = [x.T for x in S]
    acc = {}
    for side in "LR":
        v = dl.smooth([getattr(x, "act" + side) for x in S], 2)
        acc[side] = dl.smooth(dl.deriv(T, v), 2)
    windows = bench_windows(log)
    ok = []
    for i, x in enumerate(S):
        good = None not in (x.actL, x.actR, x.curL, x.curR, acc["L"][i], acc["R"][i])
        if good:
            m = (abs(x.actL) + abs(x.actR)) / 2
            good = (x.actL * x.actR > 0 and min(abs(x.actL), abs(x.actR)) >= MIN_RPM
                    and abs(x.actL - x.actR) <= MATCH * m
                    and abs(acc["L"][i]) < ACC_MAX and abs(acc["R"][i]) < ACC_MAX)
        ok.append(good)
    out, run, rid = [], [], 0

    def flush():
        nonlocal rid
        if len(run) >= MIN_RUN:
            rid += 1
            for i in run[SETTLE:]:
                x = S[i]
                ctx = ("bench" if any(a <= x.T <= b for a, b in windows)
                       else "disarm" if x.mode == "DISARM" else "driving")
                out.append((ctx, rid, (abs(x.actL) + abs(x.actR)) / 2, x.curL, x.curR))

    for i, good in enumerate(ok):
        if good and run and not (S[i].seg == S[run[-1]].seg and S[i].T - S[run[-1]].T <= 0.15):
            flush()
            run = []
        if good:
            run.append(i)
        else:
            flush()
            run = []
    flush()
    return out


def ratio_ci(rows, seed=1):
    """L/R mean-current ratio and its 95% block-bootstrap interval."""
    blocks = {}
    for ctx, rid, rpm, il, ir in rows:
        blocks.setdefault(rid, []).append((il, ir))
    chunks = []
    for rid, vals in blocks.items():
        for k in range(0, len(vals), BLOCK):
            part = vals[k:k + BLOCK]
            chunks.append((sum(a for a, _ in part), sum(b for _, b in part), len(part)))
    sl, sr = sum(c[0] for c in chunks), sum(c[1] for c in chunks)
    if sr <= 0:
        return None, None, None
    ratio = sl / sr
    if len(chunks) < 2:
        return ratio, None, None
    rng = random.Random(seed)
    boots = []
    for _ in range(BOOT):
        pick = [chunks[rng.randrange(len(chunks))] for _ in chunks]
        b = sum(c[1] for c in pick)
        if b > 0:
            boots.append(sum(c[0] for c in pick) / b)
    boots.sort()
    return ratio, boots[int(0.025 * len(boots))], boots[int(0.975 * len(boots)) - 1]


def pct(r):
    return "-" if r is None else f"{(r - 1) * 100:+.0f}%"


def analyse(log):
    rows = steady(log)
    res = {}
    for ctx in ("bench", "driving", "disarm"):
        sub = [r for r in rows if r[0] == ctx]
        if not sub:
            continue
        bins = []
        for lo, hi in BINS:
            b = [r for r in sub if r[2] >= lo and (hi is None or r[2] < hi)]
            if not b:
                continue
            il = sum(r[3] for r in b) / len(b)
            ir = sum(r[4] for r in b) / len(b)
            ratio, lo95, hi95 = ratio_ci(b) if max(il, ir) >= MIN_A and ir > 0 else (None, None, None)
            bins.append({"lo": lo, "hi": hi, "n": len(b), "runs": len({r[1] for r in b}), "iL": il, "iR": ir,
                         "ratio": ratio, "lo95": lo95, "hi95": hi95, "weak": max(il, ir) < MIN_A})
        strong = [r for b in bins if not b["weak"] for r in sub
                  if r[2] >= b["lo"] and (b["hi"] is None or r[2] < b["hi"])]
        ratio, lo95, hi95 = ratio_ci(strong) if strong else (None, None, None)
        res[ctx] = {"bins": bins, "n": len(strong), "all": len(sub), "runs": len({r[1] for r in strong}),
                    "ratio": ratio, "lo95": lo95, "hi95": hi95}
    return res


def headline(ctx, r):
    if r["ratio"] is None:
        return f"{ctx}: not enough steady current to compare ({r['all']} steady samples)"
    n = f"n={r['n']} samples, {r['n'] / 20:.0f} s in {r['runs']} runs"
    ci = f"95% CI {pct(r['lo95'])}..{pct(r['hi95'])}" if r["lo95"] is not None else "no interval (one block)"
    if r["lo95"] is not None and r["lo95"] <= 1.0 <= r["hi95"]:
        return f"{ctx}: no clear L/R difference ({pct(r['ratio'])}, {ci}; {n})"
    who = "left" if r["ratio"] >= 1 else "right"
    x = (r["ratio"] - 1) * 100 if r["ratio"] >= 1 else (1 / r["ratio"] - 1) * 100
    return f"{ctx}: {who} draws {x:.0f}% more ({n}; {ci})"


def section(log):
    """Lines for the reports and for this tool."""
    res = analyse(log)
    out = ["DRAG ASYMMETRY (steady, matched speed; motor current, positive = driving)"]
    if not log.has_motor:
        return out + ["  No DBG M lines in the log: no per-side motor current at 20 Hz."]
    if not res:
        return out + ["  No steady stretches (both wheels >= 5 RPM within 10%, < 10 RPM/s, >= 0.5 s)."]
    for ctx, r in res.items():
        out.append("  " + headline(ctx, r))
    out.append("  context  RPM     n  runs  iL A   iR A   L vs R   95% CI")
    for ctx, r in res.items():
        for b in r["bins"]:
            rng = f"{b['lo']}-{b['hi']}" if b["hi"] else f"{b['lo']}+"
            ci = (f"{pct(b['lo95'])}..{pct(b['hi95'])}" if b["lo95"] is not None else
                  "too little current" if b["weak"] else "-")
            out.append(f"  {ctx:<8} {rng:<6} {b['n']:>4}  {b['runs']:>4}  {b['iL']:>5.2f}  {b['iR']:>5.2f}  "
                       f"{pct(b['ratio']):>6}   {ci}")
    steps = bench_steps(log)
    if steps:
        out.append("  Firmware bench steps (200 Hz means over the last 2 s of each hold):")
        for wall, step, sp, il, ir, rl, rr in steps:
            if max(abs(il), abs(ir)) < MIN_A:
                continue
            out.append(f"    {wall}  {step:<8} {sp:>6.1f} RPM  iL {il:.2f}  iR {ir:.2f}  "
                       f"L vs R {pct(il / ir) if ir > 0 else '-'}")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", default=os.environ.get("CHAIR_TAP", dl.LIVE), help="tap CSV (.csv or .csv.gz)")
    ap.add_argument("--since", help="HH:MM[:SS] wall time to start from")
    ap.add_argument("--last", type=float, help="only the last N minutes")
    args = ap.parse_args(argv)
    if not os.path.exists(args.file):
        print(f"No log at {args.file}")
        return 1
    log = dl.Log(args.file, args.since, args.last)
    if not log.samples:
        print(f"No telemetry rows in {args.file}")
        return 1
    print(f"{os.path.basename(args.file)}  {log.wall(log.T[0])}-{log.wall(log.T[-1])}")
    print("\n".join(section(log)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
