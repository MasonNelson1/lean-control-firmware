"""The 12/08 study's fits (tools/lean_comp_fit.py, docs/AUTO-LEAN-COMP.md), wrapped for
Pit Wall: each returns plain numbers with a range and the words to show with them.

  turn_from_ride  the arx fit on ordinary LEAN riding: the turn gain only, rough
                  (it read 60-100% of the truth in simulation: about +-30%, and low)
  still           the rider sat still while the chair drove a script in REMOTE: all
                  three gains, within ~5% in simulation. Never tried on a chair.
"""

import glob
import os
import random

from .reps import L

NAMES = {"brake": "Braking lean compensation", "launch": "Launch lean compensation",
         "turn": "Turn lean compensation"}


def latest_log(live_dir, sd_dir):
    """The newest ride log: an SD card log (.BIN) or a live CSV, whichever is newer."""
    found = []
    for pattern in (os.path.join(sd_dir, "*.BIN"), os.path.join(sd_dir, "*.bin"),
                    os.path.join(live_dir, "20*.csv")):
        found += glob.glob(pattern)
    found = sorted(set(found), key=os.path.getmtime)
    return found[-1] if found else None


def _fmt(v):
    return None if v is None or v != v else round(v, 3)


def turn_from_ride(T, rounds=100):
    """arx turn gain at 250 ms with its 80% bootstrap range. T: lean_comp_fit Tracks."""
    blocks = L.arx_blocks(T, "a", iv=False)
    used = sum(b[1].n for b in blocks)
    rolling = sum(1 for t in T for i in range(t.n) if L._usable(t, i))
    out = dict(kind="arx-turn", rows=used, rolling_min=round(rolling * L.STEP_MS / 60000, 1),
               turn=None, lo=None, hi=None, ok=False)
    if used < 200:
        out["why"] = (f"only {used} usable rows (needs 200+: 0.6 s of unbroken data while rolling in LEAN). "
                      "Ride a few minutes of circles and S-turns both ways at two speeds.")
        return out
    g = L.arx_fast_gains(blocks)
    ci = L.bootstrap(blocks, L.arx_fast_gains, rounds)
    out.update(turn=_fmt(g["turn"]), ok=g["turn"] == g["turn"])
    if "turn" in ci:
        out["lo"], out["hi"] = _fmt(ci["turn"][0]), _fmt(ci["turn"][1])
    out["why"] = ("Rough: in simulation this fit read 60-100% of the true gain, so expect the real throw to be "
                  "up to a third higher. Use it to rank riders and to see whether a rider is far over the "
                  f"firmware's 0.3 cap, not to set the last 0.05. From {out['rolling_min']} min rolling.")
    return out


# ---------------------------------------------------------------- the sit-still run
def still_blocks(T, modes=("REMOTE",)):
    """Per 10 s block: running sums for y on (brake, launch) and x on lateral, over the
    steady stretches only (lean_comp_fit.still_gains' rule), so blocks can be resampled
    with one intercept per resample."""
    blocks = []
    for t in T:
        reg = [L.regimes(t, i, t.a) if L._usable(t, i, modes) else None for i in range(t.n)]
        for rows in L._blocks_of(t):
            by, bx = L.Normal(3), L.Normal(2)
            for i in rows:
                if i < L.STEADY_STEPS:
                    continue
                r, r0 = reg[i], reg[i - L.STEADY_STEPS]
                if r is None or r0 is None or t.y[i] is None or t.x[i] is None:
                    continue
                if any(abs(r[k] - r0[k]) > L.STEADY_TOL for k in range(3)):
                    continue
                by.add((r[0], r[1], 1.0), t.y[i])
                bx.add((r[2], 1.0), t.x[i])
            if by.n or bx.n:
                blocks.append((by, bx))
    return blocks


def still_from_blocks(blocks):
    by, bx = L.Normal(3), L.Normal(2)
    for b in blocks:
        by.merge(b[0])
        bx.merge(b[1])
    out = {"brake": float("nan"), "launch": float("nan"), "turn": float("nan")}
    if by.n > 3:
        m = by.n
        mean = [by.xx[i][2] / m for i in range(2)]
        ym = by.xy[2] / m
        A = [[by.xx[min(i, j)][max(i, j)] - m * mean[i] * mean[j] for j in range(2)] for i in range(2)]
        b = [by.xy[i] - m * mean[i] * ym for i in range(2)]
        if A[0][0] > 1e-6 and A[1][1] > 1e-6:
            s = L.solve(A, b)
            if s:
                out["brake"], out["launch"] = -s[0], -s[1]
    if bx.n > 3:
        m = bx.n
        mean = bx.xx[0][1] / m
        sxx = bx.xx[0][0] - m * mean * mean
        if sxx > 1e-6:
            out["turn"] = (bx.xy[0] - mean * bx.xy[1]) / sxx
    return out


def still(T, current=None, rounds=200, seed=1):
    """The still fit with an 80% range per gain and the next value to ride for each
    (at most 0.1 from what is in force, inside the firmware's limits, flagged when
    the fit is above the cap). current: {"brake":, "launch":, "turn":} in force."""
    blocks = still_blocks(T)
    rows = sum(b[0].n for b in blocks)
    out = dict(kind="still", rows=rows, minutes=round(rows * L.STEP_MS / 60000, 2), gains={}, ok=False)
    if rows < 100:
        out["why"] = (f"only {rows} usable steady samples in REMOTE (needs 100+: steady speed-ups, cruises, stops "
                      "and circles with the rider sitting still).")
        return out
    fit = still_from_blocks(blocks)
    rng = random.Random(seed)
    draws = {k: [] for k in fit}
    if len(blocks) >= 4:
        for _ in range(rounds):
            g = still_from_blocks([blocks[rng.randrange(len(blocks))] for _ in blocks])
            for k, v in g.items():
                if v == v:
                    draws[k].append(v)
    for k, v in fit.items():
        d = sorted(draws[k])
        lo = d[int(0.1 * (len(d) - 1))] if len(d) >= rounds // 2 else None
        hi = d[int(0.9 * (len(d) - 1))] if len(d) >= rounds // 2 else None
        lim = L.SETTING_RANGE[k]
        now = (current or {}).get(k)
        nxt = L.propose(v, now, k) if now is not None else None
        out["gains"][k] = dict(name=NAMES[k], fit=_fmt(v), lo=_fmt(lo), hi=_fmt(hi), now=now,
                               next=_fmt(nxt), above_cap=v == v and v > lim[1],
                               sure=lo is not None and hi is not None and hi - lo < 0.15)
    out["ok"] = any(g["fit"] is not None for g in out["gains"].values())
    return out


def tracks_for(path=None, lines=None, start=None, end=None):
    """Tracks for the fits. Not bridged (reps.prep): the fits count only unbroken data."""
    if lines is not None:
        return L.tracks(L.read_tap(lines), start, end)
    return L.tracks(L.load(path), start, end)
