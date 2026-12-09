r"""Fit the twin's plant (tools/twin/plant.h) to the SD logs of 2026-12-08.

    python -X utf8 tools\twin\fit_plant.py            # fit, write params/plant.json and the fit report
    python -X utf8 tools\twin\fit_plant.py --report   # only the report, with the saved parameters

How: each ride is replayed open loop through the real firmware of its build
(twin_core.replay), which gives the exact command each VESC got on every 5 ms
tick (RPM setpoint or brake current: the SD log keeps only the RPM). The plant
is then driven by those commands in 2.5 s windows, each started from the
logged wheel speeds and motor currents (multiple shooting), and its reported
wheel speed is compared with the logged STATUS_1 speed, low speeds weighted 4x.

Data:
  Mason  train  LEAN0018, LEAN0019 (a69129e3), LEAN0024 (d655fff7)
         TEST   LEAN0022 (d655fff7): never seen by the fit. It holds the
                README's forward-to-back traces (19.1, 24.4, 31.8 s).
  Brian  LEAN0008 (8512b7dc, the game build, heavier rider by seat load): his
         ride switches rider profiles, whose contents the log does not hold, so
         the replay cannot reproduce his commands. His windows use the logged
         sent RPM as the command, and only windows where no stop guard engaged
         (so no brake current can have gone out). Alternate windows train/test.
         Only his acceleration and yaw gains are his own.
A window is used only if, for the replayed rides, the replay's sent RPM agrees
with the logged one (within 2 RPM on 90% of its rows): the commands are right.
"""
import json
import math
import os
import random
import subprocess
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import twin_core as tc  # noqa: E402

WINDOW_MS = 2500
STEP_MS = 1250  # windows overlap by half: more of them start just before a stop or reversal
RIDES = [  # (name, build, rider, source, split)
    ("LEAN0018", "fixes2", 0, "replay", "train"),
    ("LEAN0019", "fixes2", 0, "replay", "train"),
    ("LEAN0022", "fixes3", 0, "replay", "test"),
    ("LEAN0024", "fixes3", 0, "replay", "train"),
    ("LEAN0008", "game", 1, "log", "alternate"),
]
RIDERS = {0: "Mason", 1: "Brian"}

# name: (initial, low, high, log scale). Starting points from first principles:
# accel: 5.1 N/A per wheel (Kt 0.106 Nm/A x 14.55 / 0.302 m) over ~160 kg.
PARAMS = {
    "accelPerAmp.0": (0.030, 0.005, 0.08, True),
    "accelPerAmp.1": (0.022, 0.005, 0.08, True),
    "yawPerAmp.0": (0.15, 0.02, 1.0, True),
    "yawPerAmp.1": (0.12, 0.02, 1.0, True),
    "side": (0.0, -0.3, 0.3, False),
    "dragL": (2.0, 0.0, 12.0, False),
    "dragR": (2.0, 0.0, 12.0, False),
    "viscL": (0.02, 0.0, 0.2, False),
    "viscR": (0.02, 0.0, 0.2, False),
    "stictionAccel": (0.2, 0.0, 2.0, False),
    "stictionYaw": (0.5, 0.0, 5.0, False),
    "scrubYaw": (0.5, 0.0, 6.0, False),
    "currentTau": (0.004, 0.0005, 0.05, True),
}
FIXED = {"dutyPerRpm": 0.00384}  # |duty| / |RPM| at low current, LEAN0024 (1434 frames)


# ---------------------------------------------------------------- windows
def classify(frames):
    """cruise / stop / reversal / pivot / other, from the logged wheel speeds in the window."""
    L = [f[2] for f in frames if f[1] == 0]
    R = [f[2] for f in frames if f[1] == 1]
    n = min(len(L), len(R))
    if n < 10:
        return "other"
    L, R = L[:n], R[:n]
    mean = [(a + b) / 2 for a, b in zip(L, R)]
    if any(a * b < 0 and abs(a - b) > 20 for a, b in zip(L, R)):
        return "pivot"
    if max(mean) > 5 and min(mean) < -5 and any(m > 5 for m in mean[: n // 2]) and any(m < -5 for m in mean[n // 2:]):
        return "reversal"
    if max(mean[: n // 3]) > 35 and min(abs(m) for m in mean[n // 2:]) < 10:
        return "stop"
    if min(abs(m) for m in mean) > 30:
        return "cruise"
    if max(abs(a) for a in L + R) < 3:
        return "still"
    return "other"


def ride_data(name, build, rider, source):
    rd = tc.ride(name)
    rows = rd.rows
    if source == "replay":
        rep, ticks = tc.replay(tc.build(build), rd)
    else:
        rep, ticks = None, [(int(r["time_ms"]), 0, r["sentL"], 0, r["sentR"]) for r in rows
                            if r["mode"] == "LEAN" and r["rpmDrive"]]
    frames, last = [], [None, None]
    for r in rows:
        for s, k in enumerate("LR"):
            if r["age" + k] >= 255 or math.isnan(r["rpm" + k]):
                continue
            at = r["time_ms"] - r["age" + k]
            if at != last[s]:
                last[s] = at
                frames.append((at, s, r["rpm" + k], r["motor" + k]))
    # Windows: LEAN, driving, no log gap, commands trusted.
    wins = []
    i = 0
    while i < len(rows):
        t0 = rows[i]["time_ms"]
        j = i
        ok = True
        agree = total = 0
        while j < len(rows) and rows[j]["time_ms"] < t0 + WINDOW_MS:
            r = rows[j]
            if r["mode"] != "LEAN" or not r["rpmDrive"] or not rd.valid[j]:
                ok = False
                break
            if source == "replay":
                total += 1
                agree += abs(rep[j]["sentL"] - r["sentL"]) <= 2 and abs(rep[j]["sentR"] - r["sentR"]) <= 2
            elif r["guardL"] or r["guardR"]:
                ok = False
                break
            j += 1
        if ok and j < len(rows) and (source != "replay" or (total and agree / total >= 0.9)):
            fr = [f for f in frames if t0 <= f[0] < t0 + WINDOW_MS]
            cls = classify(fr)
            if cls != "still":
                wins.append((t0, t0 + WINDOW_MS, cls))
            while i < len(rows) and rows[i]["time_ms"] < t0 + STEP_MS:
                i += 1
        else:
            i = max(j, i + 1)
    return ticks, frames, wins


def build_segments(split_of):
    """Writes the segments files (train, test). Returns {split: (path, [(id, ride, cls, rider)])}."""
    out = {"train": [], "test": []}
    cmds = {"train": [], "test": []}
    wid = 0
    for name, build, rider, source, split in RIDES:
        ticks, frames, wins = ride_data(name, build, rider, source)
        off = (RIDES.index((name, build, rider, source, split)) + 1) * 10_000_000  # rides do not overlap in time
        for k, (a, b, cls) in enumerate(wins):
            sp = split if split != "alternate" else ("train" if (k // 2) % 2 == 0 else "test")  # pairs: overlapping windows stay together
            out[sp].append((wid, name, cls, rider, a, b))
            cmds[sp].append(f"W,{wid},{a + off},{b + off},{rider}")
            wid += 1
        for sp in ("train", "test"):
            cmds[sp] += [f"C,{t + off},{kl},{vl:.3f},{kr},{vr:.3f}" for t, kl, vl, kr, vr in ticks]
            cmds[sp] += [f"F,{t + off},{s},{rpm:.3f},{cur:.3f}" for t, s, rpm, cur in frames]
    paths = {}
    os.makedirs(tc.OUT_DIR, exist_ok=True)
    for sp in ("train", "test"):
        p = os.path.join(tc.OUT_DIR, f"plant_{sp}.seg")
        with open(p, "w") as f:
            f.write("\n".join(cmds[sp]) + "\n")
        paths[sp] = (p, out[sp])
    return paths


# ---------------------------------------------------------------- the servers
class Server:
    def __init__(self, exe, seg):
        self.p = subprocess.Popen([exe, "plant", seg], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def send(self, line):
        self.p.stdin.write(line + "\n")
        self.p.stdin.flush()

    def read_until_end(self):
        out = []
        while True:
            line = self.p.stdout.readline()
            if not line:
                raise SystemExit("twin plant server died")
            line = line.strip()
            if line == "END":
                return out
            out.append(line)

    def evaluate(self, params):
        self.send("SET " + " ".join(f"{k}={v:.9g}" for k, v in {**FIXED, **params}.items()))
        ok = self.p.stdout.readline().strip()
        if ok != "OK":
            raise SystemExit("plant server: " + ok)
        self.send("RUN")
        lines = self.read_until_end()
        total, n = lines[0].split()[1:]
        wins = {}
        for line in lines[1:]:
            _, wid, sse, cnt, mx = line.split()
            wins[int(wid)] = (float(sse), int(cnt), float(mx))
        return float(total), int(n), wins

    def dump(self, params, path):
        self.send("SET " + " ".join(f"{k}={v:.9g}" for k, v in {**FIXED, **params}.items()))
        self.p.stdout.readline()
        self.send("DUMP " + path)
        self.read_until_end()

    def close(self):
        try:
            self.send("QUIT")
            self.p.wait(timeout=5)
        except Exception:
            self.p.kill()


def split_seg(path, parts):
    """Splits a segments file into `parts` files by window (each keeps all C/F lines it needs)."""
    lines = open(path).read().splitlines()
    W = [line for line in lines if line.startswith("W,")]
    rest = [line for line in lines if not line.startswith("W,")]
    out = []
    for k in range(parts):
        p = f"{path}.{k}"
        with open(p, "w") as f:
            f.write("\n".join(W[k::parts] + rest) + "\n")
        out.append(p)
    return out


class Pool:
    def __init__(self, exe, seg, parts):
        self.servers = [Server(exe, p) for p in split_seg(seg, parts)]

    def evaluate(self, params):
        res = [None] * len(self.servers)

        def go(i):
            res[i] = self.servers[i].evaluate(params)

        th = [threading.Thread(target=go, args=(i,)) for i in range(len(self.servers))]
        for t in th:
            t.start()
        for t in th:
            t.join()
        total = sum(r[0] for r in res)
        n = sum(r[1] for r in res)
        wins = {}
        for r in res:
            wins.update(r[2])
        return total, n, wins

    def dump(self, params, path):
        parts = []
        for k, s in enumerate(self.servers):
            s.dump(params, f"{path}.{k}")
            parts.append(f"{path}.{k}")
        with open(path, "w") as f:
            f.write("t,id,side,meas,sim,measCurrent,simCurrent\n")
            for p in parts:
                f.writelines(open(p).readlines()[1:])
                os.remove(p)

    def close(self):
        for s in self.servers:
            s.close()


# ---------------------------------------------------------------- optimiser
def to_x(params):
    return [math.log(params[k]) if PARAMS[k][3] else params[k] for k in PARAMS]


def from_x(x):
    out = {}
    for v, (k, (_, lo, hi, lg)) in zip(x, PARAMS.items()):
        v = math.exp(v) if lg else v
        out[k] = min(hi, max(lo, v))
    return out


def nelder_mead(f, x0, steps, iters):
    n = len(x0)
    pts = [list(x0)] + [[x0[j] + (steps[j] if j == i else 0) for j in range(n)] for i in range(n)]
    vals = [f(p) for p in pts]
    for it in range(iters):
        order = sorted(range(n + 1), key=lambda i: vals[i])
        pts = [pts[i] for i in order]
        vals = [vals[i] for i in order]
        if it % 20 == 0:
            print(f"  iter {it}: loss {vals[0]:.4g}", file=sys.stderr, flush=True)
        c = [sum(p[j] for p in pts[:-1]) / n for j in range(n)]
        xr = [c[j] + (c[j] - pts[-1][j]) for j in range(n)]
        fr = f(xr)
        if fr < vals[0]:
            xe = [c[j] + 2 * (c[j] - pts[-1][j]) for j in range(n)]
            fe = f(xe)
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = [c[j] + 0.5 * (pts[-1][j] - c[j]) for j in range(n)]
            fc = f(xc)
            if fc < vals[-1]:
                pts[-1], vals[-1] = xc, fc
            else:
                for i in range(1, n + 1):
                    pts[i] = [pts[0][j] + 0.5 * (pts[i][j] - pts[0][j]) for j in range(n)]
                    vals[i] = f(pts[i])
    best = min(range(n + 1), key=lambda i: vals[i])
    return pts[best], vals[best]


# ---------------------------------------------------------------- report
def report(pool, params, wins, title, dump_path):
    total, n, res = pool.evaluate(params)
    pool.dump(params, dump_path)
    # Per class: RMS error (RPM) over all frames, and over frames under 15 RPM measured.
    import csv
    meta = {w[0]: w for w in wins}
    stats = {}
    with open(dump_path) as f:
        for r in csv.DictReader(f):
            w = meta[int(r["id"])]
            key = (RIDERS[w[3]], w[2])
            e = float(r["sim"]) - float(r["meas"])
            s = stats.setdefault(key, {"n": 0, "se": 0.0, "nl": 0, "sel": 0.0, "w": set(), "abs": []})
            s["n"] += 1
            s["se"] += e * e
            s["abs"].append(abs(e))
            s["w"].add(w[0])
            if abs(float(r["meas"])) < 15:
                s["nl"] += 1
                s["sel"] += e * e
    lines = [f"{title}", "  rider  class      windows  frames  RMS RPM  median |err|  p90 |err|  RMS under 15 RPM (frames)"]
    for key in sorted(stats):
        s = stats[key]
        a = sorted(s["abs"])
        lines.append(f"  {key[0]:6} {key[1]:9} {len(s['w']):8} {s['n']:7} {math.sqrt(s['se'] / s['n']):8.2f} "
                     f"{a[len(a) // 2]:13.2f} {a[int(len(a) * 0.9)]:10.2f}  "
                     + (f"{math.sqrt(s['sel'] / s['nl']):6.2f} ({s['nl']})" if s["nl"] else "-"))
    return "\n".join(lines)


def main():
    report_only = "--report" in sys.argv
    exe = tc.build("here")
    print("preparing windows (replaying the rides through their builds) ...", file=sys.stderr)
    segs = build_segments(None)
    ntr, nte = len(segs["train"][1]), len(segs["test"][1])
    print(f"  {ntr} train windows, {nte} test windows", file=sys.stderr)
    parts = max(1, min(8, (os.cpu_count() or 4) - 1))
    train = Pool(exe, segs["train"][0], parts)
    path = os.path.join(tc.PARAMS_DIR, "plant.json")
    if report_only:
        params = json.load(open(path))["params"]
    else:
        params = {k: v[0] for k, v in PARAMS.items()}
        if os.path.exists(path):
            params.update(json.load(open(path))["params"])
        cache = {}

        def f(x):
            key = tuple(round(v, 6) for v in x)
            if key not in cache:
                cache[key] = train.evaluate(from_x(x))[0]
            return cache[key]

        x0 = to_x(params)
        steps = [0.3 if PARAMS[k][3] else max(0.1 * (PARAMS[k][2] - PARAMS[k][1]), 0.01) for k in PARAMS]
        for rnd in range(int(os.environ.get("TWIN_FIT_ROUNDS", "3"))):
            x0, best = nelder_mead(f, x0, steps, int(os.environ.get("TWIN_FIT_ITERS", "150")))
            steps = [s * 0.5 for s in steps]
            print(f"round {rnd}: loss {best:.5g}", file=sys.stderr)
        params = from_x(x0)
    test = Pool(exe, segs["test"][0], parts)
    rep = [report(train, params, segs["train"][1], "TRAIN windows (fitted on)", os.path.join(tc.OUT_DIR, "plant_train.dump.csv")),
           report(test, params, segs["test"][1], "HELD-OUT windows (never fitted on: LEAN0022, odd Brian windows)",
                  os.path.join(tc.OUT_DIR, "plant_test.dump.csv"))]
    train.close()
    test.close()
    text = "\n\n".join(rep)
    print(text)
    os.makedirs(tc.PARAMS_DIR, exist_ok=True)
    if not report_only:
        with open(path, "w") as f:
            json.dump({"params": params, "fixed": FIXED, "riders": RIDERS,
                       "source": "tools/twin/fit_plant.py on the SD logs of 2026-12-08 (see its docstring)"}, f, indent=1)
    with open(os.path.join(tc.PARAMS_DIR, "plant_fit_report.txt"), "w", encoding="utf-8") as f:
        f.write("Plant fit: simulated vs logged wheel speed (STATUS_1), 2.5 s windows started from the log.\n"
                f"Parameters: {json.dumps({k: round(v, 5) for k, v in params.items()})}\n\n" + text + "\n")


if __name__ == "__main__":
    main()
