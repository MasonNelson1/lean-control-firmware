r"""Fit the twin's rider (the body thrown by the chair) to Mason's riding, and
cut his recorded leans into the intent shapes the scoreboard plays.

    python -X utf8 tools\twin\fit_rider.py      # writes params/rider.json and params/intents.json

The model (tools/twin/sim.h, per axis, inches of centre-of-pressure shift):
    seat CoP offset = intent + s,   s'' = w^2 (K p - s) - 2 z w s'
with the pseudo-accelerations the upper body feels in the chair's frame:
    forward  p_y = -a + d r^2        (braking throws it forward; a spin throws a
                                      body sitting d metres ahead of the axle outward)
    sideways p_x = v r + d r'        (a turn throws it outward; a yaw acceleration
                                      swings a body ahead of the axle; r > 0 = left)
Fitted on Mason's LEAN riding (LEAN0018, 0019, 0022, 0024): the part of the CoP
faster than 0.4 s (a centred moving average removed from both the CoP and the
model's s) is explained by the chair's motion. The slower part is taken as his
intent. Bias, stated: his intent is not purely slow, and the chair's motion
follows his lean, so some intent leaks into the fit. The hand demos were not
used: during them the seat load swings 230-2470 counts and the CoP sits at the
back edge of the plate (he is propped on the chair, not sitting in it).

Intents (params/intents.json): CoP offset minus the fitted s, cut from his rides
around each kind of manoeuvre, times relative to the onset.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import twin_core as tc  # noqa: E402

MPS = 74.75 * 0.0254 / 60.0  # m/s per wheel RPM (wheelCircumference 74.75 in)
TRACK = 0.94
RIDES = ["LEAN0018", "LEAN0019", "LEAN0022", "LEAN0024"]
HP_S = 0.4


def motion(rows):
    """Per row: v (m/s), r (rad/s, + left), a (m/s^2), r' (rad/s^2), from the logged wheel speeds, lightly smoothed."""
    t = [r["time_ms"] / 1000 for r in rows]
    L = [0.0 if math.isnan(r["rpmL"]) else r["rpmL"] for r in rows]
    R = [0.0 if math.isnan(r["rpmR"]) else r["rpmR"] for r in rows]
    v = [(a + b) / 2 * MPS for a, b in zip(L, R)]
    w = [(b - a) * MPS / TRACK for a, b in zip(L, R)]

    def smooth(x, tau=0.04):
        out, y = [], x[0]
        for i in range(len(x)):
            dt = t[i] - t[i - 1] if i else 0.02
            y += min(1.0, dt / (tau + dt)) * (x[i] - y)
            out.append(y)
        return out

    def deriv(x):
        out = []
        for i in range(len(x)):
            j0, j1 = max(0, i - 2), min(len(x) - 1, i + 2)
            dt = t[j1] - t[j0]
            out.append((x[j1] - x[j0]) / dt if dt > 0 else 0.0)
        return out

    vs, ws = smooth(v), smooth(w)
    return t, vs, ws, smooth(deriv(vs)), smooth(deriv(ws))


def body(t, p, K, w, z):
    """The damped body driven by p (pseudo-acceleration), sub-stepped at 5 ms."""
    s = sv = 0.0
    out = []
    for i in range(len(t)):
        dt = t[i] - t[i - 1] if i else 0.0
        if dt > 0.2:  # a log gap: start over
            s = sv = 0.0
            dt = 0.0
        n = max(1, int(dt / 0.005))
        h = dt / n
        for _ in range(n):
            acc = w * w * (K * p[i] - s) - 2 * z * w * sv
            sv += acc * h
            s += sv * h
        out.append(s)
    return out


def highpass(t, x):
    out, j0, j1, acc = [], 0, 0, 0.0
    for i in range(len(t)):
        while j1 < len(t) and t[j1] <= t[i] + HP_S / 2:
            acc += x[j1]
            j1 += 1
        while t[j0] < t[i] - HP_S / 2:
            acc -= x[j0]
            j0 += 1
        out.append(x[i] - acc / (j1 - j0))
    return out


def load_segments():
    """Mason's LEAN driving stretches: (t, copDx, copDy, v, r, a, r')."""
    segs = []
    for name in RIDES:
        rd = tc.ride(name)
        rows = [r for i, r in enumerate(rd.rows) if rd.valid[i]]
        cur = []
        for r in rows:
            ok = r["mode"] == "LEAN" and not math.isnan(r["copDx"]) and r["seated"]
            if ok:
                cur.append(r)
            elif len(cur) > 100:
                segs.append((name, cur))
                cur = []
            else:
                cur = []
        if len(cur) > 100:
            segs.append((name, cur))
    out = []
    for name, rows in segs:
        t, v, r, a, ra = motion(rows)
        out.append({"t": t, "dx": [x["copDx"] for x in rows], "dy": [x["copDy"] for x in rows], "v": v, "r": r,
                    "a": a, "ra": ra, "rows": rows, "ride": name})
    return out


def pseudo(seg, d):
    py = [-a + d * r * r for a, r in zip(seg["a"], seg["r"])]
    px = [v * r + d * ra for v, r, ra in zip(seg["v"], seg["r"], seg["ra"])]
    return px, py


def loss(segs, prm):
    Kx, wx, zx, Ky, wy, zy, d = prm
    tot = 0.0
    for seg in segs:
        px, py = pseudo(seg, d)
        sx = body(seg["t"], px, Kx, wx, zx)
        sy = body(seg["t"], py, Ky, wy, zy)
        for meas, sim in ((seg["dx"], sx), (seg["dy"], sy)):
            hm, hs = highpass(seg["t"], meas), highpass(seg["t"], sim)
            tot += sum((x - y) ** 2 for x, y in zip(hm, hs))
    return tot


def nelder_mead(f, x0, steps, iters=200):
    n = len(x0)
    pts = [list(x0)] + [[x0[j] + (steps[j] if j == i else 0) for j in range(n)] for i in range(n)]
    vals = [f(p) for p in pts]
    for _ in range(iters):
        order = sorted(range(n + 1), key=lambda i: vals[i])
        pts, vals = [pts[i] for i in order], [vals[i] for i in order]
        c = [sum(p[j] for p in pts[:-1]) / n for j in range(n)]
        xr = [2 * c[j] - pts[-1][j] for j in range(n)]
        fr = f(xr)
        if fr < vals[0]:
            xe = [3 * c[j] - 2 * pts[-1][j] for j in range(n)]
            fe = f(xe)
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = [(c[j] + pts[-1][j]) / 2 for j in range(n)]
            fc = f(xc)
            if fc < vals[-1]:
                pts[-1], vals[-1] = xc, fc
            else:
                for i in range(1, n + 1):
                    pts[i] = [(pts[0][j] + pts[i][j]) / 2 for j in range(n)]
                    vals[i] = f(pts[i])
    b = min(range(n + 1), key=lambda i: vals[i])
    return pts[b], vals[b]


def bounded(x):
    Kx, wx, zx, Ky, wy, zy, d = x
    return [Kx, min(60, max(3, wx)), min(2, max(0.05, zx)), Ky, min(60, max(3, wy)), min(2, max(0.05, zy)),
            min(0.6, max(-0.3, d))]


# ---------------------------------------------------------------- intents
def intents(segs, prm):
    """Cut intent shapes around the manoeuvres. Each: list of (t_s, dx, dy) from the onset."""
    Kx, wx, zx, Ky, wy, zy, d = prm
    found = {k: [] for k in ("backup_still", "backup_roll", "spin180", "left_right", "roll180", "shot", "hard_stop",
                             "slow_turn")}
    where = {k: [] for k in found}  # (ride, cut start in s of ride time, speed then m/s, yaw rate then rad/s)
    for seg in segs:
        px, py = pseudo(seg, d)
        sx = body(seg["t"], px, Kx, wx, zx)
        sy = body(seg["t"], py, Ky, wy, zy)
        t = seg["t"]
        ix = [m - s for m, s in zip(seg["dx"], sx)]
        iy = [m - s for m, s in zip(seg["dy"], sy)]
        v = seg["v"]
        r = seg["r"]
        n = len(t)

        def straight(c, upto=1.5):
            """No real side lean in the first `upto` s after the onset (a backup or a stop, not a turn)."""
            return c and all(abs(p[1]) < 0.8 for p in c if p[0] <= upto)

        def held(c, side, secs=0.6):
            """The side lean stays past 1 in, the same way, for `secs` after the onset."""
            return c and all(p[1] * side > 1.0 for p in c if 0 <= p[0] <= secs)

        def cut(i0, before, after):
            cut.at = None
            out = []
            for j in range(n):
                if t[i0] - before <= t[j] <= t[i0] + after:
                    if cut.at is None:
                        cut.at = (seg["ride"], round(t[j], 3), round(v[j], 3), round(r[j], 3))
                    out.append((round(t[j] - t[i0], 3), round(ix[j], 4), round(iy[j], 4)))
            return out if out and out[-1][0] > after - 0.2 else None

        last = -10.0
        for i in range(1, n):
            if t[i] - last < 2.0:
                continue
            ti = t[i]
            # Backing up from a standstill: still for 0.5 s, then the back lean passes -0.3 in.
            if iy[i] < -0.3 <= iy[i - 1] and all(abs(v[j]) < 0.05 for j in range(n) if ti - 0.5 <= t[j] <= ti):
                c = cut(i, 0.5, 3.0)
                if straight(c):
                    (found["backup_still"].append(c), where["backup_still"].append(cut.at))
                    last = ti
            # Backing up from a roll: rolling forward 0.4+ m/s, then the back lean passes -0.3 in.
            elif iy[i] < -0.3 <= iy[i - 1] and v[i] > 0.4:
                c = cut(i, 0.5, 3.5)
                if straight(c):
                    (found["backup_roll"].append(c), where["backup_roll"].append(cut.at))
                    last = ti
            # Hard stop: from 1.2+ m/s the forward intent drops below 0.2 in.
            elif v[i] > 1.2 and iy[i] < 0.2 <= iy[i - 1]:
                c = cut(i, 0.5, 3.0)
                if straight(c):
                    (found["hard_stop"].append(c), where["hard_stop"].append(cut.at))
                    last = ti
            # A big side lean (past 1.2 in; full reach is 1.9): from a standstill = spin, from 0.8-1.4 m/s = rolling 180.
            elif abs(ix[i]) > 1.2 >= abs(ix[i - 1]):
                if abs(v[i]) < 0.2:
                    c = cut(i, 0.3, 2.5)
                    if held(c, math.copysign(1.0, ix[i]), 0.4):
                        # left straight into right: the side lean changes sign within 1 s of letting go
                        flip = [p for p in c if p[0] > 0.3 and p[1] * math.copysign(1.0, ix[i]) < -1.0]
                        (found["left_right" if flip else "spin180"].append(c), where["left_right" if flip else "spin180"].append(cut.at))
                        last = ti
                elif 0.8 <= v[i] <= 1.6:
                    c = cut(i, 0.3, 3.0)
                    if held(c, math.copysign(1.0, ix[i])):
                        (found["roll180"].append(c), where["roll180"].append(cut.at))
                        last = ti
            # Slow tight turn: 0.5-1.5 in side lean for most of 4 s, under 1 m/s.
            elif 0.5 < abs(ix[i]) < 1.5 and 0.1 < v[i] < 1.0:
                c = cut(i, 0.0, 4.0)
                if c and sum(0.4 < abs(p[1]) < 1.8 for p in c) > 0.6 * len(c):
                    (found["slow_turn"].append(c), where["slow_turn"].append(cut.at))
                    last = ti
            # Shooting: chair still for 3 s while the CoP moves 0.3+ in.
            elif abs(v[i]) < 0.02 and all(abs(v[j]) < 0.03 for j in range(i, min(n, i + 150))):
                c = cut(i, 0.0, 3.0)
                if c:
                    span = max(math.hypot(p[1] - c[0][1], p[2] - c[0][2]) for p in c)
                    if span > 0.3:
                        (found["shot"].append(c), where["shot"].append(cut.at))
                        last = ti
    return found, where


def main():
    segs = load_segments()
    if "--intents-only" in sys.argv:
        res = json.load(open(os.path.join(tc.PARAMS_DIR, "rider.json")))["mason"]
        prm = [res[k] for k in ("Kx", "wx", "zx", "Ky", "wy", "zy", "d")]
        found, where = intents(segs, prm)
        print({k: len(v) for k, v in found.items()})
        with open(os.path.join(tc.PARAMS_DIR, "intents.json"), "w") as fh:
            json.dump({"source": "Mason's leans minus the fitted body throw, " + ", ".join(RIDES), "intents": found,
                       "where": where}, fh)
        return
    print(f"{len(segs)} LEAN stretches, {sum(len(s['t']) for s in segs)} rows", file=sys.stderr)
    # Start: the firmware's static compensation (0.2 in per m/s^2 braking, 0.3 turn; README),
    # a body at 2 Hz (the rocking in straight riding), damping 0.3, centre of mass 0.15 m ahead.
    x0 = [0.3, 12.0, 0.3, 0.2, 12.0, 0.3, 0.15]
    f = lambda x: loss(segs, bounded(x))
    base = f(x0)
    x, best = nelder_mead(f, x0, [0.1, 4.0, 0.2, 0.1, 4.0, 0.2, 0.1], int(os.environ.get("TWIN_RIDER_ITERS", "120")))
    prm = bounded(x)
    # How much of the fast CoP does the model explain?
    var = sum(sum(v * v for v in highpass(s["t"], s["dx"])) + sum(v * v for v in highpass(s["t"], s["dy"])) for s in segs)
    names = ["Kx", "wx", "zx", "Ky", "wy", "zy", "d"]
    res = dict(zip(names, prm))
    res["explained_fast_variance"] = 1 - best / var
    res["explained_at_start"] = 1 - base / var
    print(json.dumps({k: round(v, 4) for k, v in res.items()}))
    found, where = intents(segs, prm)
    print({k: len(v) for k, v in found.items()})
    os.makedirs(tc.PARAMS_DIR, exist_ok=True)
    with open(os.path.join(tc.PARAMS_DIR, "rider.json"), "w") as fh:
        json.dump({"mason": res, "source": "tools/twin/fit_rider.py on " + ", ".join(RIDES)}, fh, indent=1)
    with open(os.path.join(tc.PARAMS_DIR, "intents.json"), "w") as fh:
        json.dump({"source": "Mason's leans minus the fitted body throw, " + ", ".join(RIDES), "intents": found,
                   "where": where}, fh)


if __name__ == "__main__":
    main()
