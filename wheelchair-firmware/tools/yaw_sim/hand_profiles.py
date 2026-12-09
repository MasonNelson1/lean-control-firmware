r"""Hand-spin profiles and gyro quality from the SD logs of 2026-12-08 (Option C,
docs/tuning-options/OPTION-C-yaw.md). Pure Python (Windows Python has no numpy).

    python -X utf8 tools\yaw_sim\hand_profiles.py <folder with LEAN00xx.csv>

Prints: every hand spin in LEAN0025 (59-89 s on the spot, 109-134 s left into
right, 150-211 s from a roll) with its duration, angle, time to 90 and 180 deg,
peak yaw rate and when, 10-90% rise, how it stops, forward speed, travel and
drift of the middle, and the inner/outer wheel ratio at the peak; the mean
profile at 0.1 s steps with its spread; the reversals; and the gyro's update
rate, lag, gain and noise against the wheel speeds.
Yaw rates are WHEEL yaw ((right - left) / 0.94 m), the units of the README.
"""
import bisect
import csv
import math
import os
import statistics as st
import sys

RPM2MS = 0.0319  # README: 1 wheel RPM = 0.0319 m/s
TRACK = 0.94
DEG = 180 / math.pi


def load(folder, name):
    rows = []
    with open(os.path.join(folder, name)) as fh:
        for r in csv.DictReader(fh):
            try:
                int(r["time_ms"])
            except (ValueError, TypeError):
                continue
            rows.append(r)
    return rows


def series(rows):
    T = [int(r["time_ms"]) / 1000 for r in rows]
    L = [float(r["rpmL"]) for r in rows]
    R = [float(r["rpmR"]) for r in rows]
    Y = [(b - a) * RPM2MS / TRACK for a, b in zip(L, R)]  # rad/s, + = left
    V = [(a + b) / 2 * RPM2MS for a, b in zip(L, R)]
    return T, L, R, Y, V


def spins(T, L, R, Y, V, t0, t1):
    i0, i1 = bisect.bisect_left(T, t0), bisect.bisect_left(T, t1)
    TH = 0.35
    out, i = [], i0
    while i < i1:
        if abs(Y[i]) > 1.0:
            s = i
            while s > 0 and abs(Y[s - 1]) > TH and Y[s - 1] * Y[i] > 0:
                s -= 1
            e = i
            while e < len(T) - 1 and abs(Y[e + 1]) > TH and Y[e + 1] * Y[i] > 0:
                e += 1
            out.append((s, e))
            i = e + 1
        else:
            i += 1
    print("dir start   dur  ang  t90  t180 peak tpk rise  stop   v0  vmin vend travel drift in/out")
    for s, e in out:
        sg = 1 if Y[s] > 0 else -1
        ang, t90, t180, x, y, h, travel = 0, None, None, 0, 0, 0, 0
        pk = max(range(s, e + 1), key=lambda k: abs(Y[k]))
        P = abs(Y[pk])
        t10 = next(T[k] for k in range(s, pk + 1) if abs(Y[k]) >= 0.1 * P)
        t90r = next(T[k] for k in range(s, pk + 1) if abs(Y[k]) >= 0.9 * P)
        for k in range(s + 1, e + 1):
            dt = T[k] - T[k - 1]
            ang += abs(Y[k]) * dt * DEG
            h += Y[k] * dt
            x += V[k] * math.cos(h) * dt
            y += V[k] * math.sin(h) * dt
            travel += V[k] * dt
            if t90 is None and ang >= 90:
                t90 = T[k] - T[s]
            if t180 is None and ang >= 180:
                t180 = T[k] - T[s]
        outer, inner = (R[pk], L[pk]) if sg > 0 else (L[pk], R[pk])
        nan = float("nan")
        print(f"{'L' if sg > 0 else 'R'} {T[s]:7.2f} {T[e]-T[s]:5.2f} {ang:4.0f} {t90 or nan:5.2f} {t180 or nan:5.2f} "
              f"{P*DEG:4.0f} {T[pk]-T[s]:4.2f} {t90r-t10:4.2f} {T[e]-T[pk]:5.2f} {V[s]:5.2f} {min(V[s:e+1]):5.2f} "
              f"{V[e]:5.2f} {travel:5.2f} {math.hypot(x, y):5.2f} {inner/outer if outer else nan:5.2f}")
    return out


def at(T, A, t):
    i = bisect.bisect_left(T, t)
    a = (t - T[i - 1]) / (T[i] - T[i - 1])
    return A[i - 1] + a * (A[i] - A[i - 1])


def profile(T, Y, V, segs, label, dur):
    starts = []
    for s, _ in segs:
        j = s
        while j > 0 and abs(Y[j]) * DEG > 5:
            j -= 1
        starts.append(T[j])
    n = int(round(dur / 0.1)) + 1
    rows = [[(1 if at(T, Y, s0 + 0.3) > 0 else -1) * at(T, Y, s0 + k * 0.1) * DEG for k in range(n)] for s0 in starts]
    cols = list(zip(*rows))
    print(label, f"({len(starts)} spins; from |yaw| > 5 deg/s; deg/s)")
    print(" t  " + "".join(f"{k*0.1:6.1f}" for k in range(n)))
    print("mean" + "".join(f"{st.mean(c):6.0f}" for c in cols))
    print("min " + "".join(f"{min(c):6.0f}" for c in cols))
    print("max " + "".join(f"{max(c):6.0f}" for c in cols))
    print("v   " + "".join(f"{st.mean(at(T, V, s0 + k*0.1) for s0 in starts):6.2f}" for k in range(n)))
    acc, dec = [], []
    for s0 in starts:
        sg = 1 if at(T, Y, s0 + 0.3) > 0 else -1
        sl = [sg * (at(T, Y, s0 + u / 100 + 0.1) - at(T, Y, s0 + u / 100)) / 0.1 * DEG for u in range(int(dur * 100))]
        acc.append(max(sl))
        dec.append(-min(sl))
    print(f"yaw acceleration (0.1 s average): up to {min(acc):.0f}-{max(acc):.0f}, stopping {min(dec):.0f}-{max(dec):.0f} deg/s^2")


def gyro(folder, name):
    rows = load(folder, name)
    T, L, R, Y, V = series(rows)
    for mode in ("LEAN", "DISARM"):
        idx = [i for i, r in enumerate(rows) if r["mode"] == mode]
        if not idx:
            continue
        gaps, prev, last = [], None, None
        for i in idx:
            v = rows[i]["yawL"]
            if v != "nan" and v != prev:
                if last is not None and T[i] - last < 1:
                    gaps.append(T[i] - last)
                last = T[i]
            prev = v
        gaps.sort()
        if gaps:
            print(f"{name} {mode}: gyro updates every {gaps[len(gaps)//2]*1000:.0f} ms (median)")
    ev, prev = [], None
    for i, r in enumerate(rows):
        if r["yawL"] != "nan" and r["yawL"] != prev and r["yawR"] != "nan":
            ev.append((T[i], float(r["yawL"]), float(r["yawR"])))
        prev = r["yawL"]
    best = None
    for lag in (-0.1, -0.08, -0.06, -0.04, -0.02, 0, 0.02, 0.04):
        se = sx = sxy = n = 0
        for t, a, b in ev:
            if not (T[0] < t - lag < T[-1]):
                continue
            g, x = (a + b) / 2, at(T, Y, t - lag)
            if abs(x) > 0.5:
                se += (g - x) ** 2
                sx += x * x
                sxy += x * g
                n += 1
        if n and (best is None or se / n < best[1]):
            best = (lag, se / n, sxy / sx, n)
    rest = [(a + b) / 2 for t, a, b in ev if abs(at(T, Y, t)) < 0.02] if len(ev) > 2 else []
    d = [a - b for _, a, b in ev]
    if best:
        print(f"{name}: gyro vs wheels best at gyro {-best[0]*1000:.0f} ms ahead, gain {best[2]:.3f}, rms {math.sqrt(best[1]):.2f} rad/s; "
              f"L-R rms {math.sqrt(sum(x*x for x in d)/len(d)):.3f}; at rest mean {st.mean(rest):.4f} sd {st.pstdev(rest):.3f} rad/s")


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else "logs/sd"
    T, L, R, Y, V = series(load(folder, "LEAN0025.csv"))
    print("== 180 on the spot, 59-89 s")
    a = spins(T, L, R, Y, V, 58, 90)
    profile(T, Y, V, a, "mean profile, 180 on the spot", 1.3)
    print("== left straight into right, 109-134 s")
    spins(T, L, R, Y, V, 108, 135)
    print("== 180 from a 0.8-1.4 m/s roll, 150-211 s (the two slow pieces at 153.8 and 156.5 s are not 180s)")
    b = [s for s in spins(T, L, R, Y, V, 149, 212) if abs(Y[max(range(s[0], s[1] + 1), key=lambda k: abs(Y[k]))]) * DEG > 150]
    profile(T, Y, V, b, "mean profile, 180 from a roll", 1.6)
    for f in ("LEAN0025.csv", "LEAN0024.csv", "LEAN0018.csv"):
        gyro(folder, f)


if __name__ == "__main__":
    main()
