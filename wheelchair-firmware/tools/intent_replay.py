r"""Open-loop replay of the rider intent estimator (src/lean_intent.h, Option D)
over decoded SD ride logs, and the failure-case report in
docs/tuning-options/OPTION-D-intent.md.

    python -X utf8 tools\intent_replay.py report [--sd DIR]
    python -X utf8 tools\intent_replay.py csv LOG.csv [key=value ...] > out.csv

`report` replays Mason's 2026-12-08 rides and prints, for each failure case,
what the firmware asked for against what the estimator would have asked for.
`csv` writes the per-row replay (see tools/intent_replay.cpp for the columns);
key=value overrides the reach and curve in force (fwd, back, side, speedexp,
turnexp, dead) or the rider model (gfwd, glat, gyaw, hz, zeta, backfull,
sideslope, startspeed, holdtau).

The reach and curves were not logged; the defaults (forward 1.7 in, back 1.59,
side 1.9, exponents 2 and 1.5, dead zone 0.25) reproduce the logged speed and
turn columns of LEAN0003/15/18/22/24 at steady speed (fitted back reach
1.60-1.65, mean squared error under 0.005; 1.59 is the back reach the
2026-12-08 session write-up found in force on every LEAN0022/24 ride).
The branch charles/lean-replay has a general replay tool (tools/lean_replay.py)
that links the whole firmware lean path; this one only adds the estimator.

OPEN LOOP: the chair's motion in each log is what the firmware's own commands
produced, and the rider reacted to that chair. The numbers say what the
estimator would have asked for at that moment, not what the ride would have
become. The closed-loop answer needs the chair twin or the court.

Windows Python, no numpy. Compiler: zig, found the way tools/run_tests.py finds it.
"""
import csv
import io
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import run_tests  # noqa: E402  (pick_compiler, find_zig)

EXE = os.path.join(ROOT, ".pio", "intent-replay", "intent_replay" + (".exe" if os.name == "nt" else ""))
SOURCES = ["tools/intent_replay.cpp", "src/driveModes/lean_layout.cpp"]
DEPS = SOURCES + ["src/lean_intent.h", "src/driveModes/lean_intent_corner.h", "src/brake_lean_comp.h",
                  "src/driveModes/lean_layout.h"]
DEFAULT_SD = os.path.join(ROOT, "logs", "sd")


def build():
    newest = max(os.path.getmtime(os.path.join(ROOT, p)) for p in DEPS)
    if os.path.isfile(EXE) and os.path.getmtime(EXE) >= newest:
        return EXE
    argv, kind = run_tests.pick_compiler(None)
    if not argv:
        sys.exit("no C++ compiler (uv tool install ziglang)")
    os.makedirs(os.path.dirname(EXE), exist_ok=True)
    extra = ["-fno-sanitize=undefined", "-ffp-contract=off"] if kind in ("zig", "clang") else []
    cmd = argv + ["-std=c++17", "-O2", *extra, "-I", os.path.join(ROOT, "src"), "-o", EXE] + \
        [os.path.join(ROOT, s) for s in SOURCES]
    subprocess.run(cmd, check=True)
    return EXE


def replay(log, overrides=()):
    out = subprocess.run([build(), log, *overrides], check=True, capture_output=True, text=True).stdout
    rows = []
    for r in csv.DictReader(io.StringIO(out)):
        rows.append({k: (v if k == "mode" else float(v)) for k, v in r.items()})
    return rows


# ---------------------------------------------------------------- the report
def window(rows, a, b):
    return [r for r in rows if a <= r["t"] <= b]


def mean(xs):
    xs = list(xs)
    return sum(xs) / len(xs) if xs else float("nan")


def reversals(xs, min_swing=0.05):
    """Direction changes of a series that move at least min_swing between turns."""
    count, direction, extreme = 0, 0, xs[0] if xs else 0.0
    for x in xs[1:]:
        if direction >= 0 and x > extreme:
            extreme = x
            direction = 1 if direction == 0 and x - xs[0] >= min_swing else direction
        if direction <= 0 and x < extreme:
            extreme = x
            direction = -1 if direction == 0 and xs[0] - x >= min_swing else direction
        if direction == 1 and extreme - x >= min_swing:
            count, direction, extreme = count + 1, -1, x
        elif direction == -1 and x - extreme >= min_swing:
            count, direction, extreme = count + 1, 1, x
    return count


def backups(rows, starts):
    print("\n## Backing up (LEAN0022): forward command while stopping and once stopped")
    print("| lean back at | stopping: firmware | stopping: estimator | stopped & leaning back: firmware | estimator | "
          "estimator state while stopping |")
    print("|---|---|---|---|---|---|")
    for t0 in starts:
        w = window(rows, t0 - 1.7, t0 + 1.5)
        # The lean-back onset: the first row the measured CoP goes 0.3 in behind
        # where it was 0.4 s before while rolling forward faster than 0.5 m/s.
        onset = next((r["t"] for i, r in enumerate(w) if r["v"] > 0.5 and i >= 20 and r["dy"] < w[i - 20]["dy"] - 0.3
                      and r["dy"] < 0.2), None)
        if onset is None:
            print(f"| {t0} | no onset found | | | | |")
            continue
        stopping = [r for r in w if onset <= r["t"] and r["v"] > 0.15]
        stop_t = stopping[-1]["t"] if stopping else onset
        stopped = [r for r in w if stop_t < r["t"] <= stop_t + 1.0]
        states = {0: "still", 1: "drive", 2: "hold"}
        st = sorted({states[int(r["state"])] for r in stopping})
        print(f"| {onset:.2f} s | {mean(r['fwSpeed'] for r in stopping):+.2f} | {mean(r['estSpeed'] for r in stopping):+.2f} | "
              f"{mean(r['fwSpeed'] for r in stopped):+.2f} | {mean(r['estSpeed'] for r in stopped):+.2f} | "
              f"{', '.join(st)} ({stop_t - onset:.2f} s to 0.15 m/s) |")
    t0 = starts[0]
    print(f"\nTrace around {t0} s, every 0.1 s (dy measured, throwY predicted, cy corrected, inches):")
    print("| t | v m/s | accel | dy | throwY | cy | firmware speed | estimator speed | state |")
    print("|---|---|---|---|---|---|---|---|---|")
    last = -1
    for r in window(rows, t0 - 1.7, t0 + 0.8):
        if r["t"] - last >= 0.099:
            last = r["t"]
            print(f"| {r['t']:.2f} | {r['v']:+.2f} | {r['accel']:+.1f} | {r['dy']:+.2f} | {r['throwY']:+.2f} | "
                  f"{r['cy']:+.2f} | {r['fwSpeed']:+.2f} | {r['estSpeed']:+.2f} | {int(r['state'])} |")


def pivot(rows, a, b):
    print(f"\n## Full side lean (LEAN0018 {a}-{b} s): forward command while the turn is held")
    w = window(rows, a, b)

    def jumps(key):
        return sum(1 for p, q in zip(w, w[1:]) if abs(q[key] - p[key]) >= 0.3)
    for key, name in (("fwSpeed", "firmware"), ("estSpeed", "estimator")):
        xs = [r[key] for r in w]
        print(f"- {name}: forward command {min(xs):+.2f} to {max(xs):+.2f}, mean {mean(xs):+.2f}, "
              f"{jumps(key)} steps of 0.3 or more between rows, {reversals(xs, 0.3)} reversals of 0.3+")
    print(f"- turn: firmware mean {mean(r['fwTurn'] for r in w):+.2f}, estimator {mean(r['estTurn'] for r in w):+.2f}; "
          f"predicted throw x {min(r['throwX'] for r in w):+.2f} to {max(r['throwX'] for r in w):+.2f} in")
    print("| t | dx | dy | throwX | cx | firmware speed/turn | estimator speed/turn |")
    print("|---|---|---|---|---|---|---|")
    last = -1
    for r in w:
        if r["t"] - last >= 0.079:
            last = r["t"]
            print(f"| {r['t']:.2f} | {r['dx']:+.2f} | {r['dy']:+.2f} | {r['throwX']:+.2f} | {r['cx']:+.2f} | "
                  f"{r['fwSpeed']:+.2f} / {r['fwTurn']:+.2f} | {r['estSpeed']:+.2f} / {r['estTurn']:+.2f} |")


def yaw_events(rows_by_log):
    """Turn command 300-500 ms after a yaw-rate jolt, signed so the jolt is +:
    the 'throws me left, throws me right' measure."""
    print("\n## After a turn-rate jolt (>= 8 rad/s^2): turn command change, signed against the jolt")
    print("| set | events | firmware +300 ms | estimator +300 ms | firmware +500 ms | estimator +500 ms |")
    print("|---|---|---|---|---|---|")
    for label, slow in (("pivots, < 0.4 m/s", True), ("rolling, > 0.8 m/s", False)):
        acc = {k: [] for k in ("f3", "e3", "f5", "e5")}
        n = 0
        for rows in rows_by_log:
            last = -10.0
            for i in range(3, len(rows) - 30):
                r = rows[i]
                dt = rows[i]["t"] - rows[i - 2]["t"]
                if dt <= 0 or dt > 0.1:
                    continue
                alpha = (rows[i]["yaw"] - rows[i - 2]["yaw"]) / dt
                if abs(alpha) < 8 or r["t"] - last < 0.5:
                    continue
                if slow != (abs(r["v"]) < 0.4) or (not slow and abs(r["v"]) < 0.8):
                    continue
                # contiguous LEAN rows for the next 0.5 s
                fut = [q for q in rows[i:i + 40] if q["t"] - r["t"] <= 0.55]
                if not fut or fut[-1]["t"] - r["t"] < 0.45:
                    continue
                last = r["t"]
                n += 1
                s = 1 if alpha > 0 else -1
                # turn > 0 is a right turn = yaw negative, so a turn change that
                # FOLLOWS a left jolt (alpha > 0) is negative; sign it so + means
                # "the command swung back against the jolt"
                base_f, base_e = r["fwTurn"], r["estTurn"]
                for ms, kf, ke in ((0.3, "f3", "e3"), (0.5, "f5", "e5")):
                    q = min(fut, key=lambda q: abs(q["t"] - r["t"] - ms))
                    acc[kf].append(s * (q["fwTurn"] - base_f))
                    acc[ke].append(s * (q["estTurn"] - base_e))
        print(f"| {label} | {n} | {mean(acc['f3']):+.3f} | {mean(acc['e3']):+.3f} | {mean(acc['f5']):+.3f} | "
              f"{mean(acc['e5']):+.3f} |")


def rocking(rows_by_log):
    print("\n## Straight riding (|turn| < 0.15, over 0.8 m/s, stretches of 2 s or more): forward command reversals")
    print("| log | seconds | firmware reversals per 10 s | estimator per 10 s | firmware 1.5-3 Hz rms | estimator |")
    print("|---|---|---|---|---|---|")
    for name, rows in rows_by_log:
        secs = fr = er = 0.0
        bf = be = []
        bf, be = [], []
        run = []

        def flush(run):
            nonlocal secs, fr, er
            if len(run) < 2 or run[-1]["t"] - run[0]["t"] < 2.0:
                return
            secs += run[-1]["t"] - run[0]["t"]
            fr += reversals([q["fwSpeed"] for q in run])
            er += reversals([q["estSpeed"] for q in run])
            for key, out in (("fwSpeed", bf), ("estSpeed", be)):
                xs = [q[key] for q in run]
                # crude band-pass: 0.1 s average minus 0.35 s average
                def avg(xs, n):
                    return [mean(xs[max(0, i - n + 1):i + 1]) for i in range(len(xs))]
                hi, lo = avg(xs, 5), avg(xs, 17)
                out.extend((h - l) ** 2 for h, l in zip(hi[17:], lo[17:]))
        for i, r in enumerate(rows):
            ok = abs(r["fwTurn"]) < 0.15 and r["v"] > 0.8 and (not run or r["t"] - run[-1]["t"] < 0.06)
            if ok:
                run.append(r)
            else:
                flush(run)
                run = [r] if abs(r["fwTurn"]) < 0.15 and r["v"] > 0.8 else []
        flush(run)
        if secs:
            print(f"| {name} | {secs:.0f} | {10 * fr / secs:.1f} | {10 * er / secs:.1f} | "
                  f"{math.sqrt(mean(bf)):.3f} | {math.sqrt(mean(be)):.3f} |")


def standstill(rows_by_log):
    print("\n## Asks from rest (chair still 0.3 s, then any command): how many get past 10%")
    print("| log | asks | peak < 10%: firmware | estimator passes | asks the firmware passed | estimator passes those |")
    print("|---|---|---|---|---|---|")
    for name, rows in rows_by_log:
        asks = small = est_small = big = est_big = 0
        still_since = None
        i = 0
        while i < len(rows):
            r = rows[i]
            if abs(r["v"]) < 0.1:
                still_since = r["t"] if still_since is None else still_since
            else:
                still_since = None
            if still_since is not None and r["t"] - still_since >= 0.3 and abs(r["fwSpeed"]) >= 0.02:
                seg = [q for q in rows[i:i + 100] if q["t"] - r["t"] <= 1.5]
                peak_f = max(abs(q["fwSpeed"]) for q in seg)
                peak_e = max(abs(q["estSpeed"]) for q in seg)
                asks += 1
                if peak_f < 0.10:
                    small += 1
                    est_small += peak_e >= 0.10
                else:
                    big += 1
                    est_big += peak_e >= 0.10
                still_since = None
                while i < len(rows) and rows[i]["t"] - r["t"] < 1.5:
                    i += 1
                continue
            i += 1
        print(f"| {name} | {asks} | {small} | {est_small} | {big} | {est_big} |")


def report(sd):
    logs = {n: os.path.join(sd, n + ".csv") for n in ("LEAN0003", "LEAN0015", "LEAN0018", "LEAN0019", "LEAN0022", "LEAN0024")}
    rows = {n: replay(p) for n, p in logs.items() if os.path.isfile(p)}
    if "LEAN0022" in rows:
        backups(rows["LEAN0022"], (19.1, 24.4, 31.8))
    if "LEAN0018" in rows:
        pivot(rows["LEAN0018"], 29.4, 30.3)
    yaw_events(list(rows.values()))
    rocking(list(rows.items()))
    standstill([(n, rows[n]) for n in rows])


def main(argv):
    if len(argv) >= 1 and argv[0] == "report":
        sd = argv[argv.index("--sd") + 1] if "--sd" in argv else DEFAULT_SD
        report(sd)
    elif len(argv) >= 2 and argv[0] == "csv":
        sys.stdout.write(subprocess.run([build(), argv[1], *argv[2:]], check=True, capture_output=True,
                                        text=True).stdout)
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
