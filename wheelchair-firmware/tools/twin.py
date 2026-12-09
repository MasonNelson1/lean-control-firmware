r"""The chair twin: the real firmware (src/main.cpp, unchanged) in closed loop
with a plant and a rider fitted to the SD logs of 2026-12-08.

    python -X utf8 tools\twin.py score                         # this checkout's src/
    python -X utf8 tools\twin.py score --build fixes6          # a build of 12/08 by name, or any commit
    python -X utf8 tools\twin.py score --src ..\other\src      # another firmware tree (a candidate)
    python -X utf8 tools\twin.py score --set reachBack=1.35 --set reverseBrake=20
    python -X utf8 tools\twin.py score --rider brian           # the heavier rider's plant (Mason's leans)
    python -X utf8 tools\twin.py validate                      # ridden builds vs the README, then fixes 4-6
    python -X utf8 tools\twin.py trace spin180 --build fixes3 --out spin.csv   # one run, every 5 ms tick
    python -X utf8 tools\twin.py replay-check                  # open-loop harness vs the logged commands

What it is, what it is not: tools/twin/README.md.
"""
import argparse
import concurrent.futures
import csv
import json
import math
import os
import statistics
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import twin_core as tc  # noqa: E402

DEG = 180 / math.pi
RPM3 = 3 * 74.75 * 0.0254 / 60  # 3 wheel RPM in m/s (the README's "near zero")

# What each manoeuvre starts from and how long it runs after the scripted lean starts.
# lead: (forward lean in, target m/s) before t = 0; None = from a standstill.
MANOEUVRES = {
    "backup_still": {"intent": "backup_still", "lead": None, "duration": 3.0,
                     "what": "back up from a standstill"},
    "backup_roll": {"intent": "backup_roll", "lead": (1.6, 1.5), "duration": 4.0,
                    "what": "forward to backward from 1.5 m/s"},
    "spin180": {"intent": "spin180", "lead": None, "duration": 2.5, "what": "180 on the spot"},
    "left_right": {"intent": "left_right", "lead": None, "duration": 2.5, "what": "left straight into right"},
    "roll180": {"intent": "roll180", "lead": (1.0, 1.1), "duration": 3.0, "what": "180 from a 1.1 m/s roll"},
    "shot": {"intent": "shot", "lead": None, "duration": 3.0, "what": "sit still, body moving as for a shot"},
    "hard_stop": {"intent": "hard_stop", "lead": (1.9, 2.5), "duration": 3.0, "what": "hard stop from 2.5 m/s"},
    "slow_turn": {"intent": "slow_turn", "lead": None, "duration": 4.0, "what": "slow tight turn"},
}
EXAMPLES = 6  # leans per manoeuvre (Mason's, spread over what was found)

# The README of 2026-12-08: hand demos (the motion wanted) and the chair on d655fff7.
README = {
    "stop_s": ("0.45-0.85", "1.4-2.1"),
    "near_zero_s": ("~0.1", "0.45-1.1"),
    "zero_to_back_s": ("0.02-0.4", "0.75-1.2 or never"),
    "top_reverse": ("0.8-1.7", "0.3-0.75"),
    "still_to_back_s": ("0.02-0.13", "1.2"),
    "t90_s": ("0.46-0.52", "0.70-1.0"),
    "t180_s": ("0.87-1.0", "1.4-1.8"),
    "peak_dps": ("230-265", "100-200"),
    "drift_m": ("0.12-0.26", "-"),
    "gap_s": ("0.04-0.08", "not measured"),
    "roll_t180_s": ("0.95-1.25", "-"),
    "roll_peak_dps": ("205-255", "~135"),
    "roll_travel_m": ("0.5-1.6", "1.4-8.6"),
    "jolts_per_min": ("-", "86 (a69129e3, 21 s), 101 (game)"),
    "creep_m": ("0", "\"chair moves under him\""),
}


# ---------------------------------------------------------------- inputs
def _json(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def params():
    p = _json(os.path.join(tc.PARAMS_DIR, "plant.json"))
    r = _json(os.path.join(tc.PARAMS_DIR, "rider.json"))
    i = _json(os.path.join(tc.PARAMS_DIR, "intents.json"))
    return p, r, i["intents"]


def pick(examples, n):
    """n examples spread evenly over the list (deterministic)."""
    if len(examples) <= n:
        return list(range(len(examples)))
    return [round(k * (len(examples) - 1) / (n - 1)) for k in range(n)]


def scenario(man, intent, plant, rider, who, settings, seed, lead=None):
    """lead: (forward lean in, m/s) to roll at before the script; default the manoeuvre's."""
    m = MANOEUVRES[man]
    lines = ["K,3.69"]
    lines += [f"P,{k},{v}" for k, v in settings.items()]
    rid = 1 if who == "brian" else 0
    for k, v in plant["params"].items():
        if "." in k:
            base, r = k.split(".")
            if int(r) == rid:
                lines.append(f"A,{base},{v}")
        else:
            lines.append(f"A,{k},{v}")
    for k, v in plant["fixed"].items():
        lines.append(f"A,{k},{v}")
    for k in ("Kx", "wx", "zx", "Ky", "wy", "zy", "d"):
        lines.append(f"B,{k},{rider['mason'][k]}")
    # Mason: neutral (0, -2.65) in, 1000 counts on the plate (medians of LEAN0018/22/24).
    # Brian: 1750 counts (LEAN0004-0008); his body and leans are taken as Mason's.
    lines += ["B,neutralX,0.0", "B,neutralY,-2.65", f"B,load,{1750 if who == 'brian' else 1000}", "B,noise,2"]
    lead = m["lead"] if lead is None else lead
    if lead:
        lines.append(f"L,{lead[0]},{lead[1]},8")
    # The script starts where the cut starts (up to 0.5 s before the onset of the lean).
    t0 = intent[0][0]
    for t, dx, dy in intent:
        lines.append(f"I,{t - t0:.3f},{dx},{dy}")
    lines += [f"E,{m['duration'] - t0}", f"R,{seed}"]
    return "\n".join(lines) + "\n"


def run_sim(exe, text, overrides=()):
    work = os.path.join(tc.OUT_DIR, "work")
    os.makedirs(work, exist_ok=True)
    fd, scn = tempfile.mkstemp(suffix=".scn", dir=work)
    with os.fdopen(fd, "w") as f:
        f.write(text)
    out = scn[:-4] + ".csv"
    p = subprocess.run([exe, "sim", scn, out, *overrides], capture_output=True, text=True)
    os.remove(scn)
    if p.returncode:
        raise SystemExit("twin sim failed: " + (p.stderr.strip() or str(p.returncode)))
    with open(out, newline="") as f:
        rows = [{k: (v if k in ("kindL", "kindR") else float(v)) for k, v in r.items()} for r in csv.DictReader(f)]
    os.remove(out)
    return rows


# ---------------------------------------------------------------- metrics
def first(rows, cond, start=0.0):
    for r in rows:
        if r["t"] >= start and cond(r):
            return r["t"]
    return None


def metrics(man, rows, onset=0.0):
    """onset: when, after the script starts, the recorded lean crossed its threshold."""
    run = [r for r in rows if r["t"] >= 0]
    if not run:
        return {}
    out = {}
    if man in ("backup_roll", "hard_stop"):
        v0 = run[0]["v"]
        t_dec = first(run, lambda r: r["v"] < v0 - 0.1) or 0.0
        t_stop = first(run, lambda r: r["v"] <= RPM3, t_dec)
        out["from_mps"] = v0
        out["stop_s"] = (t_stop - t_dec) if t_stop is not None else None
        if t_stop is not None and man == "backup_roll":
            t_leave = first(run, lambda r: abs(r["v"]) > RPM3, t_stop)
            out["near_zero_s"] = (t_leave - t_stop) if t_leave is not None else None
            t_back = first(run, lambda r: r["v"] <= -0.5, t_stop)
            # From the last moment inside the +-3 RPM band before reaching 0.5 m/s backward.
            inband = [r["t"] for r in run if t_back is not None and t_stop <= r["t"] <= t_back and abs(r["v"]) <= RPM3]
            out["zero_to_back_s"] = (t_back - inband[-1]) if (t_back is not None and inband) else None
            out["top_reverse"] = -min(min(r["v"] for r in run), 0.0)
        if t_stop is not None and man == "hard_stop":
            out["decel"] = (v0 - RPM3) / max(t_stop - t_dec, 1e-3)
    elif man == "backup_still":
        t_move = first(run, lambda r: r["v"] < -RPM3)
        t_back = first(run, lambda r: r["v"] <= -0.5)
        out["still_to_back_s"] = (t_back - onset) if t_back is not None else None
        out["move_to_back_s"] = (t_back - t_move) if (t_back is not None and t_move is not None) else None
        out["top_reverse"] = -min(min(r["v"] for r in run), 0.0)
    elif man in ("spin180", "roll180", "left_right"):
        h0 = run[0]["heading"]
        t_start = first(run, lambda r: abs(r["yawRate"]) * DEG > 10) or 0.0
        t90 = first(run, lambda r: abs(r["heading"] - h0) * DEG >= 90)
        t180 = first(run, lambda r: abs(r["heading"] - h0) * DEG >= 180)
        peak = max(abs(r["yawRate"]) for r in run) * DEG
        tpk = next(r["t"] for r in run if abs(r["yawRate"]) * DEG >= peak - 1e-6)
        if man == "spin180":
            out["t90_s"] = (t90 - t_start) if t90 is not None else None
            out["t180_s"] = (t180 - t_start) if t180 is not None else None
            out["peak_dps"] = peak
            out["peak_at_s"] = tpk - t_start
            upto = [r for r in run if t180 is None or r["t"] <= t180]
            out["drift_m"] = math.hypot(upto[-1]["x"] - run[0]["x"], upto[-1]["y"] - run[0]["y"])
        elif man == "roll180":
            out["roll_t180_s"] = (t180 - t_start) if t180 is not None else None
            out["roll_peak_dps"] = peak
            upto = [r for r in run if t180 is None or r["t"] <= t180]
            c, s = math.cos(h0), math.sin(h0)
            out["roll_travel_m"] = max((r["x"] - run[0]["x"]) * c + (r["y"] - run[0]["y"]) * s for r in upto)
            out["reached_180"] = t180 is not None
        else:
            # The pause between the two spins: yaw under 20 deg/s between the first and second peaks.
            sgn = [r["yawRate"] for r in run]
            first_dir = next((math.copysign(1, y) for y in sgn if abs(y) * DEG > 60), 0)
            i1 = next((i for i, y in enumerate(sgn) if y * first_dir * DEG > 60), None)
            i2 = next((i for i, y in enumerate(sgn) if i1 is not None and i > i1 and y * first_dir * DEG < -60), None)
            if i1 is not None and i2 is not None:
                lo = [run[i]["t"] for i in range(i1, i2) if abs(sgn[i]) * DEG < 20]
                out["gap_s"] = (lo[-1] - lo[0] + 0.005) if lo else 0.0
            else:
                out["gap_s"] = None
            out["peak_dps"] = peak
            out["body_throw_in"] = max(abs(r["bodyX"]) for r in run)
    elif man == "shot":
        out["creep_m"] = max(math.hypot(r["x"] - run[0]["x"], r["y"] - run[0]["y"]) for r in run)
        out["max_wheel_rpm"] = max(max(abs(r["rpmL"]), abs(r["rpmR"])) for r in run)
    elif man == "slow_turn":
        # The README's jolt: 300 RPM/s or more between two 50 ms rows (15 RPM in 50 ms), either wheel.
        rows50, nxt = [], run[0]["t"]
        for r in run:
            if r["t"] >= nxt:
                rows50.append(r)
                nxt += 0.05
        span = (run[-1]["t"] - run[0]["t"]) / 60
        for key, src in (("jolts_per_min", "meas"), ("jolts_median_per_min", "med" if "medL" in run[0] else "meas")):
            j = 0
            for a, b in zip(rows50, rows50[1:]):
                j += sum(abs(b[src + s] - a[src + s]) >= 15 for s in "LR")
            out[key] = j / span
        out["mean_mps"] = statistics.mean(abs(r["v"]) for r in run)
    return out


def summarize(values):
    vals = [v for v in values if v is not None]
    miss = len(values) - len(vals)
    if not vals:
        return f"never ({miss}/{len(values)})"
    vals.sort()
    med = vals[len(vals) // 2]
    s = f"{med:.2f} [{vals[0]:.2f}-{vals[-1]:.2f}]" if len(vals) > 1 else f"{med:.2f}"
    return s + (f" never {miss}/{len(values)}" if miss else "")


# ---------------------------------------------------------------- scoring
def score(exe, settings=None, who="mason", overrides=(), examples=EXAMPLES, seeds=(1,)):
    plant, rider, intents = params()
    jobs = []
    for man, m in MANOEUVRES.items():
        ex = intents.get(m["intent"], [])
        for k in pick(ex, examples):
            for seed in seeds:
                jobs.append((man, k, seed, -ex[k][0][0], scenario(man, ex[k], plant, rider, who, settings or {}, seed)))
    results = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as pool:
        futs = {pool.submit(run_sim, exe, text, list(overrides)): (man, k, seed, on) for man, k, seed, on, text in jobs}
        for fu in concurrent.futures.as_completed(futs):
            man, k, seed, on = futs[fu]
            results.setdefault(man, []).append(metrics(man, fu.result(), on))
    return results


ROWS = [  # (manoeuvre, metric, label)
    ("backup_roll", "stop_s", "fwd->back: stop (s)"),
    ("backup_roll", "near_zero_s", "fwd->back: near zero, +-3 RPM (s)"),
    ("backup_roll", "zero_to_back_s", "fwd->back: zero to 0.5 m/s back (s)"),
    ("backup_roll", "top_reverse", "fwd->back: top reverse (m/s)"),
    ("backup_still", "still_to_back_s", "standstill -> 0.5 m/s back, from the lean (s)"),
    ("backup_still", "move_to_back_s", "standstill -> 0.5 m/s back, from first motion (s)"),
    ("spin180", "t90_s", "180 on the spot: 90 deg (s)"),
    ("spin180", "t180_s", "180 on the spot: 180 deg (s)"),
    ("spin180", "peak_dps", "180 on the spot: peak (deg/s)"),
    ("spin180", "drift_m", "180 on the spot: drift (m)"),
    ("left_right", "gap_s", "left into right: gap (s)"),
    ("left_right", "body_throw_in", "left into right: body thrown sideways (in)"),
    ("roll180", "roll_t180_s", "180 from a roll: 180 deg (s)"),
    ("roll180", "roll_peak_dps", "180 from a roll: peak (deg/s)"),
    ("roll180", "roll_travel_m", "180 from a roll: forward travel (m)"),
    ("hard_stop", "stop_s", "hard stop from 2.5 m/s (s)"),
    ("slow_turn", "jolts_per_min", "slow tight turn: wheel jolts / min"),
    ("slow_turn", "jolts_median_per_min", "  ... same, glitches removed (5-frame median)"),
    ("shot", "creep_m", "shooting: chair creep (m)"),
]


def table(cols, readme=True):
    """cols: [(title, results)]. Prints the scoreboard."""
    head = f"{'':52}" + "".join(f"{t:>30}" for t, _ in cols)
    if readme:
        head += f"{'hand (README)':>16}{'chair d655fff7':>22}"
    print(head)
    for man, key, label in ROWS:
        line = f"{label:52}"
        for _, res in cols:
            line += f"{summarize([r.get(key) for r in res.get(man, [])]):>30}"
        if readme:
            h, c = README.get(key, ("-", "-")) if not (man == "hard_stop") else ("-", "-")
            line += f"{h:>16}{c:>22}"
        print(line)


def cmd_score(a):
    settings = dict(s.split("=", 1) for s in a.set or [])
    cols = []
    for vs in a.vs or []:  # baselines first, so the candidate is the last column
        cols.append((f"twin: {vs}", score(tc.build(vs), {}, a.rider, examples=a.examples)))
    exe = tc.build(a.build, a.src)
    res = score(exe, settings, a.rider, examples=a.examples)
    label = a.src or a.build or "this checkout"
    if settings:
        label += " +" + ",".join(f"{k}={v}" for k, v in settings.items())
    cols.append((f"twin: {label}"[:29], res))
    table(cols)
    print("\nMedian [range] over", a.examples, "of Mason's recorded leans per manoeuvre; 'never' = not reached in the run.")
    print("Hand = the motion wanted (README, a floor); chair = what d655fff7 did with Mason.")


def cmd_validate(a):
    builds = ["fixes2", "fixes3", "fixes4", "fixes5", "fixes6"]
    res = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        futs = {b: pool.submit(lambda b=b: score(tc.build(b), {}, a.rider, examples=a.examples)) for b in builds}
        for b in builds:
            res[b] = futs[b].result()
    print("RIDDEN builds (compare with the README's chair column):")
    table([("a69129e3 (fixes 2)", res["fixes2"]), ("d655fff7 (fixes 3)", res["fixes3"])])
    print("\nNEVER RIDDEN (predictions):")
    table([("fixes 4", res["fixes4"]), ("fixes 5", res["fixes5"]), ("fixes 6", res["fixes6"])], readme=True)


RIDE_BUILD = {"LEAN0018": "fixes2", "LEAN0019": "fixes2", "LEAN0022": "fixes3", "LEAN0024": "fixes3"}
MPS = 74.75 * 0.0254 / 60


def logged_rows(rd, start_s, dur_s):
    """The ride's own motion over [start, start + dur] in the twin's row format (t from start)."""
    # The logged speeds glitch at low speed (one frame jumps 5-15 RPM and back, the hall
    # speed estimate): motion comes from a 5-row median; the raw speeds stay in meas*
    # for the README's jolt count, and the median in med* for a jolt count without the glitches.
    rows = [r for r in rd.rows if -0.1 <= r["time_ms"] / 1000 - start_s <= dur_s + 0.1]

    def med(i, key):
        vals = [0.0 if math.isnan(rows[j][key]) else rows[j][key] for j in range(max(0, i - 2), min(len(rows), i + 3))]
        return sorted(vals)[len(vals) // 2]

    out, h, x, y, last = [], 0.0, 0.0, 0.0, None
    for i, r in enumerate(rows):
        t = r["time_ms"] / 1000 - start_s
        if t < 0 or t > dur_s:
            continue
        L, R = med(i, "rpmL"), med(i, "rpmR")
        v, w = (L + R) / 2 * MPS, (R - L) * MPS / 0.94
        if last is not None:
            dt = t - last
            h += w * dt
            x += v * math.cos(h) * dt
            y += v * math.sin(h) * dt
        last = t
        out.append({"t": t, "v": v, "yawRate": w, "heading": h, "x": x, "y": y, "rpmL": L, "rpmR": R,
                    "measL": 0.0 if math.isnan(r["rpmL"]) else r["rpmL"], "measR": 0.0 if math.isnan(r["rpmR"]) else r["rpmR"],
                    "medL": L, "medR": R, "bodyX": float("nan")})
    return out


def relive(examples_per_kind=8):
    """Every intent cut from a ridden build, run in the twin from the speed the chair had, against the log."""
    plant, rider, intents = params()
    where = _json(os.path.join(tc.PARAMS_DIR, "intents.json"))["where"]
    rides = {}
    jobs = []
    for man, m in MANOEUVRES.items():
        cuts = intents.get(m["intent"], [])
        for k in pick(cuts, examples_per_kind):
            ride, t0, v0, _ = where[m["intent"]][k]
            if ride not in RIDE_BUILD:
                continue
            lead = (min(1.9, 0.6 + 0.7 * v0), v0) if v0 > 0.1 else ()
            jobs.append((man, k, ride, t0, -cuts[k][0][0], scenario(man, cuts[k], plant, rider, "mason", {}, 1, lead)))
            rides.setdefault(ride, None)
    for ride in rides:
        rides[ride] = tc.ride(ride)
    exes = {b: tc.build(b) for b in set(RIDE_BUILD.values())}
    out = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as pool:
        futs = {pool.submit(run_sim, exes[RIDE_BUILD[ride]], text): (man, k, ride, t0, on)
                for man, k, ride, t0, on, text in jobs}
        for fu in concurrent.futures.as_completed(futs):
            man, k, ride, t0, on = futs[fu]
            dur = MANOEUVRES[man]["duration"] + on
            twin = metrics(man, fu.result(), on)
            meas = metrics(man, logged_rows(rides[ride], t0, dur), on)
            out.setdefault(man, []).append((ride, t0, meas, twin))
    return out


def print_relive(res):
    print(f"{'':52}{'events':>8}{'chair (log)':>30}{'twin':>30}{'median |twin-chair|':>22}")
    for man, key, label in ROWS:
        ev = res.get(man, [])
        meas = [e[2].get(key) for e in ev]
        twin = [e[3].get(key) for e in ev]
        diffs = sorted(abs(a - b) for a, b in zip(meas, twin) if a is not None and b is not None)
        d = f"{diffs[len(diffs) // 2]:.2f}" if diffs else "-"
        print(f"{label:52}{len(ev):>8}{summarize(meas):>30}{summarize(twin):>30}{d:>22}")
    print("\nSame events, same leans: each row runs Mason's lean from a ridden build's log (LEAN0018/19 on a69129e3,"
          "\nLEAN0022/24 on d655fff7) through that build in the twin, from the speed the chair had, and measures the"
          "\nlog over the same window. 'never' = not reached within the window.")


def cmd_relive(a):
    print_relive(relive(a.examples))


def cmd_trace(a):
    plant, rider, intents = params()
    m = MANOEUVRES[a.manoeuvre]
    ex = intents[m["intent"]]
    k = pick(ex, a.examples)[min(a.example, len(pick(ex, a.examples)) - 1)]
    settings = dict(s.split("=", 1) for s in a.set or [])
    rows = run_sim(tc.build(a.build, a.src), scenario(a.manoeuvre, ex[k], plant, rider, a.rider, settings, 1))
    with open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in metrics(a.manoeuvre, rows, -ex[k][0][0]).items()}))
    print(f"wrote {a.out} ({len(rows)} ticks)")


def cmd_replay_check(a):
    for name, build in (("LEAN0018", "fixes2"), ("LEAN0019", "fixes2"), ("LEAN0022", "fixes3"), ("LEAN0024", "fixes3")):
        rd = tc.ride(name)
        rows, _ = tc.replay(tc.build(build), rd)
        out = []
        for key, tol in (("speed", 0.01), ("turn", 0.01), ("sentL", 1.0), ("sentR", 1.0)):
            e = [abs(lr[key] - r[key]) for i, (lr, r) in enumerate(zip(rd.rows, rows))
                 if lr["mode"] == "LEAN" and not lr["stopped"] and rd.valid[i] and not math.isnan(lr[key])]
            out.append(f"{key} within {tol:g}: {sum(x <= tol for x in e) / max(len(e), 1):.1%}")
        print(f"{name} ({build}, {len(e)} driving rows): " + ", ".join(out))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("score", "validate", "trace", "replay-check", "relive"):
        p = sub.add_parser(name)
        if name == "trace":
            p.add_argument("manoeuvre", choices=sorted(MANOEUVRES))
            p.add_argument("--out", required=True)
            p.add_argument("--example", type=int, default=0)
        if name not in ("replay-check",):
            p.add_argument("--rider", choices=["mason", "brian"], default="mason")
            p.add_argument("--examples", type=int, default=EXAMPLES)
        if name in ("score", "trace"):
            p.add_argument("--build", help="fixes2..fixes6, game, prefix, or a commit (default: this checkout's src/)")
            p.add_argument("--src", help="a firmware src/ directory to build against instead")
            p.add_argument("--set", action="append", help="name=value: a firmware setting (twin_fw.cpp names, ids, "
                                                          "or display names), repeatable")
            if name == "score":
                p.add_argument("--vs", action="append", help="a build or commit to show next to it (repeatable)")
    a = ap.parse_args(argv)
    {"score": cmd_score, "validate": cmd_validate, "trace": cmd_trace, "replay-check": cmd_replay_check,
     "relive": cmd_relive}[a.cmd](a)


if __name__ == "__main__":
    main()
