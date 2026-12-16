r"""Replay a recorded ride's leans through the firmware's own lean code with other settings.

    python -X utf8 tools\lean_replay.py logs\sd\LEAN0024.csv                      # match check + scores, ride's settings
    python -X utf8 tools\lean_replay.py logs\sd\LEAN0024.csv --set reachBack=1.1 --set revKnee=0.5,0.4
    python -X utf8 tools\lean_replay.py logs\sd\LEAN0022.csv --sweep revKnee=off,0.5:0.4,0.5:0.5 --sweep reachBack=1.35,1.1
    python -X utf8 tools\lean_replay.py logs\sd\LEAN0018.csv --sweep sideTau=0,0.1,0.2,0.3
    python -X utf8 tools\lean_replay.py logs\sd\LEAN0022.csv --hand 143000      # the hand demo's motion, from 143 s on
    python -X utf8 tools\lean_replay.py LEAN0022.csv --out replay.csv            # per-sample replay next to the log

Takes a decoded SD log (NAME.csv, with NAME.BIN or NAME.tap.csv next to it for the text
lines) or the .BIN itself. Never writes next to the log unless --out says so.

How it works: tools/lean_replay/lean_replay.cpp links LeanDriveMode.cpp, lean_layout.cpp
and DriveSettings.cpp and includes brake_lean_comp.h, lean_wheel_targets.h,
rpm_setpoint_pid.h, stop_band_guard.h and turn_brake_hold.h unchanged; main.cpp's control
tick, standstillHold and setMotorPower are static there, so those few lines are copied
(marked in the .cpp). It is built with the native-test compiler (zig) into .pio/lean-replay.
The log gives it the four raw seat sensors (the median the firmware used), the calibration
presses (the 20-sample averages they logged), the measured wheel speeds with the time each
VESC frame arrived (from ageL/ageR) and the VESC gyro yaw. It runs the 5 ms control tick
between log samples.

What it cannot know, and how it fills in (said again in every report):
  - Seat readings between two log samples (about 20 ms apart, four control ticks): linearly
    interpolated. The tick at each logged sample gets the logged reading exactly.
  - Settings: the log carries no settings dump. RIDE_SETTINGS below holds what each build is
    known to have run (code defaults + the values its flash seeded); live Bluetooth changes
    would not be known. The match check is what tells whether this guess is right.
  - The empty-seat re-zero of the plate baseline (RAM only, not logged): the configured
    baseline is used; the match check shows whether the CoP agrees.
  - VESC frames that arrived between two log samples: lost. The log samples on fresh frames,
    so this is rare.

What it is and is not (open loop): the rider's recorded body movement is fed in unchanged,
as are the wheel speeds the chair actually had. With other settings the chair would have
moved differently, and so would his body. So: it ranks settings on the leans he actually
made, and shows a setting that is plainly unstable on its face; it cannot predict feel.
Compensation changes (braking/launch/turn) depend on the chair's own acceleration, which a
different setting would change, so those answers hold only for the first few hundred ms of a
manoeuvre.
"""

import argparse
import bisect
import csv
import glob
import itertools
import math
import os
import io
import zipfile
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import run_tests  # noqa: E402
import sd_decode  # noqa: E402

CIRC_M = 74.75 * 0.0254
MPS_PER_RPM = CIRC_M / 60.0
MAX_SPEED = 4.91744
FULL_RPM = MAX_SPEED / MPS_PER_RPM
MODE_NUM = {"LEAN": 0, "REMOTE": 1, "DISARM": 2, "ASSIST": 3}

SOURCES = ["tools/lean_replay/lean_replay.cpp", "src/driveModes/LeanDriveMode.cpp", "src/driveModes/lean_layout.cpp",
           "src/config/DriveSettings.cpp", "src/config/Registry.cpp", "src/config/Persistence.cpp",
           "src/config/Protocol.cpp"]
INCLUDES = ["tests/native/lean_stubs", "tests/native/config_stubs", "src"]
OUT_DIR = os.path.join(ROOT, ".pio", "lean-replay")

# What each build ran (saved settings; the log has no settings dump). Mason's EEPROM since the
# 12/05 seed: reaches 1.88/1.59/1.90/1.90, empty plate 391/406/427/400, smoother kd 0.5 and
# jerk 2500, forward smoothing near standstill (lowTau) 0.15. Everything else: the
# DriveSettings.cpp defaults (knees 0.5->0.25 and 0.35->0.2, braking 0.2, launch 0.2, turn
# 0.235, lean filter off, standstill breakaway 0.10).
#
# d655fff7 (3c19b6b) was meant to seed lowTau 0.08 and back reach 1.35, and its first boot
# (LEAN0021) logged "settings-seeded gen=2". It did not stick: setup() calls activateProfile()
# right after the seed, Protocol::selectProfile() resets the registry and loads the stored
# profile 1 over it, and the 2 s save then stores the profile's values. LEAN0022's back leans
# fit 1.59 exactly, not 1.35 (copDy -0.571 -> speed -0.057; 1.35 would give -0.085), and its
# sent RPM agree with lowTau 0.15 (71% within 1 RPM) far better than 0.08 (49%). So the seed
# events are not applied here.
SEEDED = {"reachForward": "1.88", "reachBack": "1.59", "reachLeft": "1.90", "reachRight": "1.90",
          "emptyPlate": "391,406,427,400", "kd": "0.5", "maxJerk": "2500", "lowTau": "0.15"}
# The replay's own timing (not a chair setting): a VESC frame counts for the ticks from 2.5 ms
# after it arrived. Fitted on LEAN0022: speed within 0.01 on 76% of samples at 0, 98% at 2.5.
REPLAY_TIMING = {"frameLag": "2.5"}
RIDE_SETTINGS = {
    "d655fff7": dict(SEEDED),                       # 3c19b6b, charles/mason-fixes-3 (see above)
    "a69129e3": dict(SEEDED),                       # the build before it: standstill hold already in
    "8512b7dc": {**SEEDED, "breakaway": "0"},       # the game build, before the standstill hold
}
DEFAULT_RIDE = dict(SEEDED)  # an unknown (newer) build: what d655fff7 had

# The hand demonstration on 2026-12-08 (LEAN0022 from 143 s): what backing up should look like.
HAND = {"ask_0p5_within_s": 0.2, "top_lo": 0.8, "top_hi": 1.7}
TOP_SLACK = 0.05  # m/s: a top of 1.72 (revMax 0.35) still counts as in the hand's range


# ---------------------------------------------------------------- the ride
class Ride:
    def __init__(self, path):
        self.path = path
        self.name = os.path.splitext(os.path.basename(path))[0]
        self.rows, self.texts, self.stamp = load(path)
        self.events = ride_events(self.texts)
        knobs = [e for e in self.events if e[1] == "K"]
        self.knob_ms = float(knobs[0][2][0]) if knobs else 3.69
        self.settings = {**RIDE_SETTINGS.get(self.stamp, DEFAULT_RIDE), **REPLAY_TIMING}
        self.settings["speedLimit"] = f"{self.knob_ms}"
        self.t = [r["time_ms"] for r in self.rows]
        # The second after a gap in the log (records the card dropped) is not scored.
        self.valid = [True] * len(self.rows)
        self.gaps = []
        for i in range(1, len(self.rows)):
            if self.t[i] - self.t[i - 1] > 100:
                self.gaps.append((self.t[i - 1], self.t[i]))
                j = i
                while j < len(self.rows) and self.t[j] - self.t[i] < 1000:
                    self.valid[j] = False
                    j += 1
        self.synthesized = synthesize_calibrations(self) + infer_knob(self)
        self.events = sorted(self.events + self.synthesized, key=lambda e: (e[0], "KCRE".index(e[1])))

    def known_build(self):
        return self.stamp in RIDE_SETTINGS


def load(path):
    """(rows, [(ms, text)], stamp). Rows as sd_decode's sample dicts."""
    stem, ext = os.path.splitext(path)
    if ext.lower() == ".bin" or os.path.exists(stem + ".BIN"):
        log = sd_decode.read(path if ext.lower() == ".bin" else stem + ".BIN")
        return log.samples, log.texts, log.header.get("stamp", "")
    rows = []
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({k: (v if k == "mode" else float(v)) for k, v in r.items()})
            rows[-1]["time_ms"] = int(rows[-1]["time_ms"])
    texts, stamp = [], ""
    tap = stem + ".tap.csv"
    if os.path.exists(tap):
        with open(tap, encoding="utf-8") as f:
            next(f, None)
            for line in f:
                hms, _, text = line.rstrip("\n").partition(",")
                if not text or text[0].isdigit():
                    continue
                h, m, s = hms.split(":")
                texts.append((int(round((int(h) * 3600 + int(m) * 60 + float(s)) * 1000)), text))
                if text.startswith("SD FILE") and "stamp=" in text:
                    stamp = text.split("stamp=")[1].split()[0]
    return rows, texts, stamp


def ride_events(texts):
    """Calibration presses (C), releases (E), hold calibrations (R) and seeded settings (P)."""
    events, cal_open = [], False
    for ms, line in texts:
        if line.startswith("Knobs: speed") and "m/s" in line:
            try:
                events.append((ms, "K", [f"{float(line.split('(')[1].split()[0]):g}"]))
            except (IndexError, ValueError):
                pass
        elif line.startswith("** Calibrated") and "floor" in line:
            vals = {kv.split("=")[0]: kv.split("=")[1] for kv in line.replace("*", "").split() if "=" in kv}
            events.append((ms, "C", [vals["F"], vals["B"], vals["L"], vals["R"]]))
            cal_open = True
        elif "btn cal up" in line and cal_open:
            events.append((ms, "E", []))
            cal_open = False
        elif line.startswith("Reach calibration complete:"):
            w = line.replace(",", " ").split()
            events.append((ms, "R", [w[w.index(k) + 1] for k in ("forward", "back", "left", "right")]))
    return events


def floors_for(neutral, empty, load=1100.0):
    """Raw readings whose centre of pressure is `neutral` (x, y), for a calibration the log
    lost: bilinear weights on the plate's corners, refined by Newton steps on the real CoP."""
    xs = [p[0] for p in CORNERS]
    ys = [p[1] for p in CORNERS]
    u = (neutral[0] - min(xs)) / (max(xs) - min(xs))
    v = (neutral[1] - min(ys)) / (max(ys) - min(ys))

    def cop(u, v):
        w = [(1 - u) * v, (1 - u) * (1 - v), u * (1 - v), u * v]  # F front-left, B back-left, L back-right, R front-right
        return (sum(a * p[0] for a, p in zip(w, CORNERS)), sum(a * p[1] for a, p in zip(w, CORNERS))), w

    for _ in range(20):
        (x, y), _ = cop(u, v)
        (xu, yu), _ = cop(u + 1e-4, v)
        (xv, yv), _ = cop(u, v + 1e-4)
        a, b, c, d = (xu - x) / 1e-4, (xv - x) / 1e-4, (yu - y) / 1e-4, (yv - y) / 1e-4
        det = a * d - b * c
        ex, ey = neutral[0] - x, neutral[1] - y
        u += (d * ex - b * ey) / det
        v += (-c * ex + a * ey) / det
    _, w = cop(u, v)
    return [str(int(round(e + load * max(0.0, wi)))) for e, wi in zip(empty, w)]


KNOB_FRACTIONS = (0.25, 0.50, 0.75, 1.00)  # drive_knobs.h SpeedFraction


def infer_knob(ride):
    """The speed knob caps the wheel targets. A knob turn the card dropped is not in the text
    lines; when a LEAN stretch's logged targets top out exactly at another position's cap,
    that position is taken for the stretch (a K event, listed in every report)."""
    knobs = sorted((e[0], float(e[2][0])) for e in ride.events if e[1] == "K")
    out, start, top = [], None, 0.0

    def close(start, top):
        known = next((v for t, v in reversed(knobs) if t <= start), knobs[0][1] if knobs else 3.69)
        for f in KNOB_FRACTIONS:
            cap = f * MAX_SPEED / MPS_PER_RPM
            if abs(top - cap) < 0.3 and abs(f * MAX_SPEED - known) > 0.05:
                out.append((start, "K", [f"{f * MAX_SPEED:.2f}"]))

    for r in ride.rows:
        if r["mode"] == "LEAN":
            if start is None:
                start, top = r["time_ms"], 0.0
            for k in ("targetL", "targetR"):
                if not math.isnan(r[k]):
                    top = max(top, abs(r[k]))
        elif start is not None:
            close(start, top)
            start = None
    if start is not None:
        close(start, top)
    return out


def synthesize_calibrations(ride):
    """A LEAN stretch that drives with no calibration press logged in it (the card dropped the
    line): its neutral is still in the log (copX - copDx, copY - copDy), so a calibration is
    made up that gives the same neutral. Returned as C/E events, and listed in every report."""
    empty = [int(x) for x in ride.settings.get("emptyPlate", "427,391,406,400").split(",")]
    real = [e[0] for e in ride.events if e[1] == "C"]
    out, start = [], None
    for i, r in enumerate(ride.rows):
        lean = r["mode"] == "LEAN"
        if lean and (start is None):
            start = r["time_ms"]
        if not lean:
            start = None
            continue
        if r["stopped"] or math.isnan(r["copDx"]):
            continue
        if any(start <= t <= r["time_ms"] for t in real) or any(e[0] >= start for e in out):
            continue
        nx, ny = r["copX"] - r["copDx"], r["copY"] - r["copDy"]
        floors = floors_for((nx, ny), empty)
        out.append((start, "C", floors))
        out.append((start, "E", []))
    return out


def write_input(ride, path):
    with open(path, "w", encoding="utf-8") as f:
        for name, value in ride.settings.items():
            f.write(f"P,{name},{value}\n")
        for ms, kind, vals in ride.events:
            if kind in "KCER":
                f.write(",".join([kind, str(ms), *vals]) + "\n")
        for r in ride.rows:
            f.write("S,%d,%d,%d,%d,%d,%d,%s,%s,%d,%d,%s,%s\n" % (
                r["time_ms"], MODE_NUM.get(r["mode"], 2), r["rawF"], r["rawB"], r["rawL"], r["rawR"],
                _s(r["rpmL"]), _s(r["rpmR"]), r["ageL"], r["ageR"], _s(r["yawL"]), _s(r["yawR"])))


def _s(v):
    return "nan" if v is None or (isinstance(v, float) and math.isnan(v)) else repr(float(v))


# ---------------------------------------------------------------- build and run
def build(historical=False):
    """Compile lean_replay.cpp against the firmware (cached on every file it reaches)."""
    cxx, kind = run_tests.pick_compiler(None)
    if not cxx:
        raise SystemExit("No C++ compiler. On Windows: uv tool install ziglang")
    os.makedirs(OUT_DIR, exist_ok=True)
    flags = [*run_tests.WARNINGS, "-O2", *run_tests.EXTRA_FLAGS[kind]]
    sources = SOURCES + run_tests.HOST_LIBM
    key, _ = run_tests.cache_key(run_tests.compiler_id(cxx), flags, INCLUDES, sources)
    revision = "31ca12c5da6bb4ed52a0d088e8e65ea0e23dc8ab"
    if historical:
        key += revision
    name = "lean_replay_dec08" if historical else "lean_replay"
    exe = os.path.join(OUT_DIR, name + run_tests.EXE)
    key_file = os.path.join(OUT_DIR, name + ".key")
    if os.path.isfile(exe) and os.path.isfile(key_file) and open(key_file).read() == key:
        return exe
    cmd = [*cxx, *flags, *[a for d in INCLUDES for a in ("-I", d)], *sources, "-o", exe]
    # Use the sources the replay was validated against for the December 8 logs.
    # Current firmware adds side suppression and reverse shaping even with options off.
    with tempfile.TemporaryDirectory() as tmp:
        if historical:
            archive = subprocess.check_output(["git", "archive", "--format=zip", revision, "src"], cwd=ROOT)
            with zipfile.ZipFile(io.BytesIO(archive)) as files:
                files.extractall(tmp)
            src = Path(tmp) / "src"
            cmd = [str(src / arg[4:]) if arg == "src" or arg.startswith("src/") else arg for arg in cmd]
        p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if p.returncode:
        raise SystemExit("lean_replay.cpp did not compile:\n" + p.stdout + p.stderr)
    with open(key_file, "w") as f:
        f.write(key)
    return exe


def run(exe, ride, overrides, workdir):
    """Replay `ride` with `overrides` ({name: value}). Returns the output rows (dicts of floats)."""
    inp = os.path.join(workdir, ride.name + ".in")
    if not os.path.exists(inp):
        write_input(ride, inp)
    fd, out = tempfile.mkstemp(prefix=ride.name + ".", suffix=".csv", dir=workdir)  # one per run: runs go in parallel
    os.close(fd)
    args = [f"{k}={v}" for k, v in overrides.items()]
    p = subprocess.run([exe, inp, out, *args], capture_output=True, text=True)
    if p.returncode:
        raise SystemExit(p.stderr.strip() or f"lean_replay failed ({p.returncode})")
    with open(out, newline="") as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    os.remove(out)
    return rows


# ---------------------------------------------------------------- match
def match_report(ride, rep):
    """How closely the replay with the ride's settings reproduces the logged commands."""
    cols = [("speed", "speed", 1.0, 0.01), ("turn", "turn", 1.0, 0.01), ("targetL", "targetL", 1.0, 1.0),
            ("targetR", "targetR", 1.0, 1.0), ("sentL", "sentL", 1.0, 1.0), ("sentR", "sentR", 1.0, 1.0)]
    out = {}
    driving = [i for i, r in enumerate(ride.rows) if r["mode"] == "LEAN" and not r["stopped"] and ride.valid[i]]
    for name, rc, scale, tol in cols:
        errs = sorted(abs(ride.rows[i][name] - rep[i][rc] * scale) for i in driving
                      if not math.isnan(ride.rows[i][name]))
        if not errs:
            continue
        out[name] = {"n": len(errs), "median": errs[len(errs) // 2], "p95": errs[int(len(errs) * 0.95)],
                     "p99": errs[int(len(errs) * 0.99)], "max": errs[-1],
                     "within": sum(e <= tol for e in errs) / len(errs), "tol": tol}
    # stopped/driving agreement and the CoP check (raw -> CoP with the configured empty plate)
    agree = sum(bool(ride.rows[i]["stopped"]) == bool(rep[i]["stopped"]) for i, r in enumerate(ride.rows)
                if r["mode"] == "LEAN")
    lean_n = sum(r["mode"] == "LEAN" for r in ride.rows)
    out["_stopped_agree"] = (agree, lean_n)
    out["_cop"] = cop_check(ride)
    return out


CORNERS = [(-5.75, 3.0), (-5.75, -4.1875), (5.3125, -4.25), (5.375, 2.9375)]


def cop_check(ride):
    empty = [int(x) for x in ride.settings.get("emptyPlate", "427,391,406,400").split(",")]
    errs = []
    for r in ride.rows:
        if math.isnan(r["copX"]):
            continue
        f = [max(0, r[k] - e) for k, e in zip(("rawF", "rawB", "rawL", "rawR"), empty)]
        tot = sum(f)
        if tot < 50:
            continue
        x = sum(a * p[0] for a, p in zip(f, CORNERS)) / tot
        y = sum(a * p[1] for a, p in zip(f, CORNERS)) / tot
        errs.append(max(abs(x - r["copX"]), abs(y - r["copY"])))
    errs.sort()
    return (errs[len(errs) // 2], errs[int(len(errs) * 0.99)], errs[-1]) if errs else None


def print_match(ride, m):
    print(f"\n{ride.name} (build {ride.stamp or '?'}{'' if ride.known_build() else ', NOT a known build: settings guessed'}"
          f", knob {ride.knob_ms} m/s at the start): replay with the ride's settings vs the log, LEAN driving samples")
    for name, v in m.items():
        if name.startswith("_"):
            continue
        unit = "RPM" if name[0] in "ts" and name not in ("speed",) and name != "turn" else ""
        print(f"  {name:8s} n={v['n']:5d}  median {v['median']:.4f}  p95 {v['p95']:.4f}  p99 {v['p99']:.4f}  "
              f"max {v['max']:.3f} {unit}  within {v['tol']:g}: {100 * v['within']:.1f}%")
    for t, kind, floors in ride.synthesized:
        if kind == "K":
            print(f"  APPROXIMATED: speed knob for the LEAN stretch from {t / 1000:.1f} s taken as {floors[0]} m/s (the "
                  f"logged targets top out there; the knob line was dropped)")
        if kind == "C":
            print(f"  APPROXIMATED: no calibration press logged for the LEAN stretch from {t / 1000:.1f} s (dropped by "
                  f"the card); one is made up from the neutral the log still shows (raw {'/'.join(floors)})")
    if ride.gaps:
        lost = sum(b - a for a, b in ride.gaps) / 1000
        print(f"  {len(ride.gaps)} gaps in the log ({lost:.0f} s missing); the second after each is not scored")
    a, n = m["_stopped_agree"]
    print(f"  stopped/driving flag agrees on {a}/{n} LEAN samples")
    if m["_cop"]:
        print(f"  CoP from the raw sensors vs logged CoP: median {m['_cop'][0]:.4f} in, p99 {m['_cop'][1]:.4f}, "
              f"max {m['_cop'][2]:.3f}")


# ---------------------------------------------------------------- scores
def mean_rpm(r):
    return 0.5 * (r["rpmL"] + r["rpmR"])


def reversals(ride, deadzone=0.25, lean_margin=0.15):
    """Forward-to-back reversals Mason drove: rolling forward >= 0.4 m/s, the wheels come to a
    stop (mean <= 0.05 m/s), and his CoP goes behind the dead zone (logged copDy below
    -(deadzone + margin)) within 1.5 s before to 1.0 s after the stop. Returns stop times (ms)."""
    rows, out, armed = ride.rows, [], False
    for i, r in enumerate(rows):
        if (r["mode"] != "LEAN" or r["stopped"] or not ride.valid[i] or math.isnan(r["rpmL"])
                or math.isnan(r["rpmR"])):
            armed = False
            continue
        v = mean_rpm(r) * MPS_PER_RPM
        if v >= 0.4:
            armed = True
        elif armed and v <= 0.05:
            armed = False
            t0 = r["time_ms"]
            lo, hi = bisect.bisect_left(ride.t, t0 - 1500), bisect.bisect_right(ride.t, t0 + 1000)
            if any(rows[j]["mode"] == "LEAN" and not math.isnan(rows[j]["copDy"])
                   and rows[j]["copDy"] < -(deadzone + lean_margin) for j in range(lo, hi)):
                out.append(t0)
    return out


def hand_reversals(ride, start_ms):
    """The hand demo (DISARM, pushed by hand): the same stop detector on the measured wheels."""
    rows, res, armed, peak = ride.rows, [], False, 0.0
    for i, r in enumerate(rows):
        if r["time_ms"] < start_ms or math.isnan(r["rpmL"]) or math.isnan(r["rpmR"]):
            continue
        v = mean_rpm(r) * MPS_PER_RPM
        if v >= 0.4:
            peak = max(peak if armed else 0.0, v)
            armed = True
        elif armed and v <= 0.05:
            armed = False
            t0 = r["time_ms"]
            j = i
            seq = []
            while j < len(rows) and rows[j]["time_ms"] <= t0 + 3000:
                if not math.isnan(rows[j]["rpmL"]):
                    seq.append((rows[j]["time_ms"] - t0, mean_rpm(rows[j]) * MPS_PER_RPM))
                j += 1
            t05 = next((t for t, v2 in seq if v2 <= -0.5), None)
            near0 = sum(1 for t, v2 in seq if abs(v2) <= 0.1 and t <= (t05 or 3000)) * 0.02
            top = -min((v2 for _, v2 in seq), default=0.0)
            if top >= 0.3:
                res.append({"t": t0, "peak_fwd": peak, "t_back_0p5": t05, "top_back": top, "near_zero_s": near0})
            peak = 0.0
    return res


def window_min(times, vals, t0, w):
    lo, hi = bisect.bisect_left(times, t0), bisect.bisect_right(times, t0 + w)
    return min(vals[lo:hi], default=0.0)


def reversal_scores(ride, rep, stops):
    t = ride.t
    ask = [0.5 * (r["targetL"] + r["targetR"]) * MPS_PER_RPM for r in rep]
    cmd = [r["smoothed"] * MPS_PER_RPM for r in rep]
    res = []
    for t0 in stops:
        lo = bisect.bisect_left(t, t0 - 1000)
        hi = bisect.bisect_right(t, t0 + 3000)
        neg = next((t[j] - t0 for j in range(lo, hi) if ask[j] < -0.02), None)
        to05 = next((t[j] - t0 for j in range(bisect.bisect_left(t, t0 - 500), hi) if ask[j] <= -0.5), None)
        cmd05 = next((t[j] - t0 for j in range(bisect.bisect_left(t, t0 - 500), hi) if cmd[j] <= -0.5), None)
        res.append({
            "t": t0, "neg_ms": neg, "ask_0p5_ms": to05, "cmd_0p5_ms": cmd05,
            "ask_0p2": -window_min(t, ask, t0, 200), "ask_0p5": -window_min(t, ask, t0, 500),
            "ask_1p0": -window_min(t, ask, t0, 1000), "top": -window_min(t, ask, t0, 3000),
            "cmd_0p5": -window_min(t, cmd, t0, 500), "cmd_1p0": -window_min(t, cmd, t0, 1000),
        })
    return res


def standstill_scores(ride, rep, move=0.02, meant_rpm=10.0):
    """Stopped (both wheels <= 3 RPM for >= 0.3 s in the log), LEAN driving. How much of that
    time the replayed command would move the chair (|wheel command| >= `move` of full speed)
    without the standstill hold, and with it (the hold not holding). Episodes: runs of
    would-move-with-the-hold; one counts as meant when the log shows the chair really driving
    off (mean >= meant_rpm) within 1.5 s of its start, else as unasked (body movement)."""
    rows, t = ride.rows, ride.t
    still_since, still_ms, ask_ms, hold_ms, episodes, meant = None, 0, 0, 0, 0, 0
    moving = False
    for i, r in enumerate(rows):
        ok = (r["mode"] == "LEAN" and not r["stopped"] and ride.valid[i] and not math.isnan(r["rpmL"])
              and not math.isnan(r["rpmR"]))
        if not ok or abs(r["rpmL"]) > 3 or abs(r["rpmR"]) > 3:
            still_since, moving = None, False
            continue
        if still_since is None:
            still_since = r["time_ms"]
        if r["time_ms"] - still_since < 300:
            continue
        dt = (t[i] - t[i - 1]) if i else 20
        still_ms += dt
        c = max(abs(rep[i]["cmdL"]), abs(rep[i]["cmdR"]))
        ask_ms += dt if c >= move else 0
        now_moving = c >= move and rep[i]["held"] < 0.5
        hold_ms += dt if now_moving else 0
        if now_moving and not moving:
            episodes += 1
            hi = bisect.bisect_right(t, t[i] + 1500)
            if any(not math.isnan(rows[j]["rpmL"]) and abs(mean_rpm(rows[j])) >= meant_rpm for j in range(i, hi)):
                meant += 1
        moving = now_moving
    return {"still_s": still_ms / 1000, "ask_frac": ask_ms / still_ms if still_ms else 0.0,
            "hold_frac": hold_ms / still_ms if still_ms else 0.0,
            "breakaways": episodes, "meant": meant, "unasked": episodes - meant}


def side_segments(ride, rep, full=0.9, max_mps=1.5):
    """Index runs where the replay sees a full side lean (|turn| >= full) at low speed."""
    segs, cur = [], []
    for i, r in enumerate(ride.rows):
        ok = (r["mode"] == "LEAN" and ride.valid[i] and not rep[i]["stopped"] and abs(rep[i]["turn"]) >= full
              and not math.isnan(r["rpmL"]) and abs(mean_rpm(r)) * MPS_PER_RPM < max_mps)
        if ok:
            cur.append(i)
        elif cur:
            segs.append(cur)
            cur = []
    if cur:
        segs.append(cur)
    return [s for s in segs if len(s) >= 5]


def side_scores(ride, rep, segs, step=0.3, within_ms=100):
    """In full side leans: jumps of the forward command (>= `step` within 0.1 s), the largest
    change of the forward wheel target within 0.1 s, and the command's total variation per s."""
    t = ride.t
    jumps, max_dspeed, max_dfwd, tv, dur = 0, 0.0, 0.0, 0.0, 0.0
    for seg in segs:
        dur += (t[seg[-1]] - t[seg[0]]) / 1000
        last_jump = -1e9
        for a, i in enumerate(seg):
            if a:
                tv += abs(rep[i]["speed"] - rep[seg[a - 1]]["speed"])
            j = a
            while j + 1 < len(seg) and t[seg[j + 1]] - t[i] <= within_ms:
                j += 1
            ds = max(abs(rep[seg[k]]["speed"] - rep[i]["speed"]) for k in range(a, j + 1))
            fwd = lambda r: 0.5 * (r["targetL"] + r["targetR"])  # noqa: E731
            df = max(abs(fwd(rep[seg[k]]) - fwd(rep[i])) for k in range(a, j + 1))
            max_dspeed, max_dfwd = max(max_dspeed, ds), max(max_dfwd, df)
            if ds >= step and t[i] - last_jump > within_ms:
                jumps += 1
                last_jump = t[i]
    return {"segments": len(segs), "seconds": dur, "jumps": jumps, "jumps_per_s": jumps / dur if dur else 0.0,
            "max_dspeed": max_dspeed, "max_dfwd_rpm": max_dfwd, "tv_per_s": tv / dur if dur else 0.0}


def change_delays(ride, ref, rep, side_from=0.9, min_change=0.25):
    """How late the side-smoothed forward command follows a real change of ask. A real change:
    in a full side lean (|turn| >= side_from: where the jumps are and the smoothing is whole), the unsmoothed
    command's 0.25 s median moves by >= min_change between 0.3 s before and 0.3 s after, and
    is still there 0.6 s after (within 0.15). Delay: when the smoothed command's 0.25 s median
    crosses the halfway level, minus when the unsmoothed one did. Jumps that come straight back
    are not real changes and are not counted."""
    t = ride.t
    idx = [i for i, r in enumerate(ride.rows) if r["mode"] == "LEAN" and ride.valid[i] and not ref[i]["stopped"]]
    if not idx:
        return []
    ts = [t[i] for i in idx]
    sp = [ref[i]["speed"] for i in idx]
    sm = [rep[i]["speed"] for i in idx]
    turn = [abs(ref[i]["turn"]) for i in idx]

    def med(vals, at):
        lo, hi = bisect.bisect_left(ts, at - 125), bisect.bisect_right(ts, at + 125)
        return statistics.median(vals[lo:hi]) if hi - lo >= 3 else None

    delays, last = [], -1e9
    for a in range(len(idx)):
        if turn[a] < side_from or ts[a] - last < 600:
            continue
        before, after, later = med(sp, ts[a] - 300), med(sp, ts[a] + 300), med(sp, ts[a] + 600)
        if None in (before, after, later) or abs(after - before) < min_change or abs(later - after) > 0.15:
            continue
        level, up = 0.5 * (before + after), after > before
        lo = bisect.bisect_left(ts, ts[a] - 400)
        hi = bisect.bisect_right(ts, ts[a] + 1500)
        t_ref = next((ts[k] for k in range(lo, hi) if (m := med(sp, ts[k])) is not None and (m >= level) == up), None)
        t_sm = next((ts[k] for k in range(lo, hi) if (m := med(sm, ts[k])) is not None and (m >= level) == up), None)
        if t_ref is None:
            continue
        delays.append(max(0, (t_sm if t_sm is not None else ts[hi - 1]) - t_ref))
        last = ts[a]
    return delays


# ---------------------------------------------------------------- reports
def fmt(v, unit="", d=2):
    return "-" if v is None else f"{v:.{d}f}{unit}"


def print_scores(ride, rep, label=""):
    stops = reversals(ride)
    rv = reversal_scores(ride, rep, stops)
    print(f"\n{ride.name}{label}: forward-to-back reversals ({len(rv)}); ask = mean wheel target, "
          f"cmd = after the forward smoother; m/s backward; times from the wheels stopping")
    print("   t (s)  ask<0 at  ask -0.5 at  cmd -0.5 at  ask@0.2  ask@0.5  ask@1.0  top(3s)")
    for r in rv:
        print(f"  {r['t'] / 1000:6.1f}  {fmt(r['neg_ms'], ' ms', 0):>8s}  {fmt(r['ask_0p5_ms'], ' ms', 0):>11s}  "
              f"{fmt(r['cmd_0p5_ms'], ' ms', 0):>11s}  {r['ask_0p2']:7.2f}  {r['ask_0p5']:7.2f}  {r['ask_1p0']:7.2f}  "
              f"{r['top']:7.2f}")
    print(f"  hand target: 0.5 m/s back within ~{HAND['ask_0p5_within_s']} s of stopping, "
          f"top {HAND['top_lo']}-{HAND['top_hi']} m/s")
    st = standstill_scores(ride, rep)
    print(f"  standing still {st['still_s']:.1f} s: the command would move the chair {100 * st['ask_frac']:.0f}% of it "
          f"without the hold, {100 * st['hold_frac']:.0f}% with it, in {st['breakaways']} breakaways "
          f"({st['meant']} followed by real driving, {st['unasked']} not)")
    segs = side_segments(ride, rep)
    sd = side_scores(ride, rep, segs)
    print(f"  full side lean (|turn| >= 0.9, under 1.5 m/s): {sd['seconds']:.1f} s in {sd['segments']} runs; "
          f"forward command jumps >= 0.3 in 0.1 s: {sd['jumps']} ({sd['jumps_per_s']:.2f}/s), largest "
          f"{sd['max_dspeed']:.2f}; forward wheel target largest step {sd['max_dfwd_rpm']:.0f} RPM in 0.1 s")
    return rv, st, sd


def summarize(rides, reps, ref_reps=None):
    """One line of numbers per candidate, across all rides."""
    rv, st, sd = [], {"still_s": 0, "ask_ms": 0, "hold_ms": 0, "breakaways": 0, "unasked": 0}, []
    delays = []
    for ride, rep in zip(rides, reps):
        rv += reversal_scores(ride, rep, reversals(ride))
        s = standstill_scores(ride, rep)
        st["still_s"] += s["still_s"]
        st["ask_ms"] += s["ask_frac"] * s["still_s"]
        st["hold_ms"] += s["hold_frac"] * s["still_s"]
        st["breakaways"] += s["breakaways"]
        st["unasked"] += s["unasked"]
        segs = side_segments(ride, rep)
        sd.append(side_scores(ride, rep, segs))
        if ref_reps is not None:
            delays += change_delays(ride, ref_reps[rides.index(ride)], rep)
    n = len(rv)
    hit = sum(1 for r in rv if r["ask_0p5_ms"] is not None and r["ask_0p5_ms"] <= 200)
    in_top = sum(1 for r in rv if HAND["top_lo"] <= r["top"] <= HAND["top_hi"] + TOP_SLACK)
    cmd_hit = sum(1 for r in rv if r["cmd_0p5_ms"] is not None and r["cmd_0p5_ms"] <= 400)
    cmd_times = sorted(r["cmd_0p5_ms"] if r["cmd_0p5_ms"] is not None else 9999 for r in rv)
    med = lambda k: statistics.median([r[k] for r in rv]) if rv else 0.0  # noqa: E731
    dur = sum(s["seconds"] for s in sd)
    return {
        "reversals": n, "hit_0p5_in_0p2": hit, "top_in_range": in_top, "cmd_hit_0p4": cmd_hit,
        "cmd_0p5_med": cmd_times[len(cmd_times) // 2] if cmd_times else None,
        "ask_0p2": med("ask_0p2"), "ask_0p5": med("ask_0p5"), "ask_1p0": med("ask_1p0"), "top": med("top"),
        "still_s": st["still_s"], "ask_frac": st["ask_ms"] / st["still_s"] if st["still_s"] else 0.0,
        "hold_frac": st["hold_ms"] / st["still_s"] if st["still_s"] else 0.0,
        "breakaways": st["breakaways"], "unasked": st["unasked"], "meant": st["breakaways"] - st["unasked"],
        "unasked_per_min": st["unasked"] / (st["still_s"] / 60) if st["still_s"] else 0.0,
        "side_s": dur, "jumps": sum(s["jumps"] for s in sd),
        "jumps_per_s": sum(s["jumps"] for s in sd) / dur if dur else 0.0,
        "max_dspeed": max((s["max_dspeed"] for s in sd), default=0.0),
        "delay_med": statistics.median(delays) if delays else None,
        "delay_p90": sorted(delays)[int(len(delays) * 0.9)] if delays else None, "changes": len(delays),
    }


def parse_sweep(items):
    """["revKnee=off,0.5:0.4", "reachBack=1.35,1.1"] -> every combination as {name: value}."""
    axes = []
    for item in items:
        name, _, vals = item.partition("=")
        axes.append([(name, v.replace(":", ",")) for v in vals.split(",")])
    return [dict(c) for c in itertools.product(*axes)] if axes else [{}]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+", help="SD logs (NAME.csv with NAME.BIN or NAME.tap.csv next to it, or the .BIN)")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="override a setting for the replay (see lean_replay.cpp for names)")
    ap.add_argument("--sweep", action="append", default=[], metavar="NAME=V1,V2,..",
                    help="try every combination (knees as in:out, e.g. revKnee=off,0.5:0.4)")
    ap.add_argument("--hand", type=float, metavar="MS", help="report the hand demo's motion from this time (ms)")
    ap.add_argument("--out", help="write the per-sample replay (first log, --set settings) to this csv")
    ap.add_argument("--no-match", action="store_true", help="skip the match check")
    args = ap.parse_args(argv)

    paths = [p for pat in args.logs for p in (glob.glob(pat) or [pat])]
    rides = [Ride(p) for p in paths]
    executables = {old: build(old) for old in {r.known_build() for r in rides}}
    sets = dict(s.split("=", 1) for s in args.set)
    with tempfile.TemporaryDirectory() as work:
        for ride in rides:  # before any parallel run reads them
            write_input(ride, os.path.join(work, ride.name + ".in"))
        if args.hand is not None:
            for ride in rides:
                hr = hand_reversals(ride, args.hand)
                print(f"\n{ride.name}: hand demo from {args.hand / 1000:.1f} s, measured wheels (m/s)")
                for h in hr:
                    print(f"  {h['t'] / 1000:6.1f} s  forward {h['peak_fwd']:.2f}  near zero {h['near_zero_s']:.2f} s  "
                          f"0.5 back at {fmt(h['t_back_0p5'], ' ms', 0)}  top back {h['top_back']:.2f}")
        if not args.sweep:
            for ride in rides:
                if not args.no_match:
                    base = run(executables[ride.known_build()], ride, {}, work)
                    print_match(ride, match_report(ride, base))
                rep = run(executables[ride.known_build()], ride, sets, work)
                print_scores(ride, rep, f" with {sets}" if sets else " (the ride's settings)")
                if args.out and ride is rides[0]:
                    write_out(ride, rep, args.out)
            print_limits()
            return 0
        combos = parse_sweep(args.sweep)
        # Side smoothing is judged against the same settings without it (the delay column).
        side = any(float(c.get("sideTau", sets.get("sideTau", "0"))) > 0 for c in combos)
        refs = [{**c, "sideTau": "0"} for c in combos] if side else []
        jobs = [(c, r) for c in combos + refs for r in rides]
        with ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 2) - 1)) as pool:
            outs = list(pool.map(lambda cr: run(executables[cr[1].known_build()], cr[1], {**sets, **cr[0]}, work), jobs))
        n = len(combos) * len(rides)
        print(f"\nSweep over {', '.join(p.name for p in rides)} (open loop; see the limits below). "
              f"Hand target: 0.5 m/s back within 0.2 s of the wheels stopping, top 0.8-1.7 m/s.")
        print("  rev = reversals; hit0.2 = ask reaches 0.5 m/s back within 0.2 s of the wheels stopping; topOK = top "
              "ask in 0.8-1.7; ask@x = largest ask back within x s (median, m/s); cmd = after the forward smoother "
              "(hit within 0.4 s, median time to 0.5 m/s back); still = share of standstill time the command would "
              "move the chair without the hold / with it, and breakaways not followed by real driving (meant ones in "
              "brackets); side = full-side-lean forward command jumps >= 0.3 in 0.1 s per s, largest, delay of real "
              "changes vs no side smoothing")
        print("  setting                              rev  hit0.2  topOK  ask@0.2 ask@0.5 ask@1.0  top | cmd hit0.4 "
              "med ms | still: ask% held% unasked (meant) | side: jumps/s  maxStep  delay med/p90 (n)")
        for k, c in enumerate(combos):
            ref = outs[n + k * len(rides):n + (k + 1) * len(rides)] if side else None
            s = summarize(rides, outs[k * len(rides):(k + 1) * len(rides)], ref)
            label = " ".join(f"{n}={v}" for n, v in c.items()) or "(ride)"
            print(f"  {label:36s} {s['reversals']:4d}  {s['hit_0p5_in_0p2']:6d}  {s['top_in_range']:5d}  "
                  f"{s['ask_0p2']:7.2f} {s['ask_0p5']:7.2f} {s['ask_1p0']:7.2f} {s['top']:5.2f} | "
                  f"{s['cmd_hit_0p4']:7d} {fmt(s['cmd_0p5_med'], '', 0):>6s} | "
                  f"{100 * s['ask_frac']:9.0f} {100 * s['hold_frac']:6.0f} {s['unasked']:8d} ({s['meant']:3d}) | "
                  f"{s['jumps_per_s']:8.2f}  "
                  f"{s['max_dspeed']:7.2f}  {fmt(s['delay_med'], '', 0)}/{fmt(s['delay_p90'], '', 0)} ms "
                  f"({s['changes']})")
        print_limits()
    return 0


def write_out(ride, rep, path):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        cols = list(rep[0].keys())
        w.writerow(["time_ms", "mode", "log_speed", "log_turn", "log_targetL", "log_targetR", "rpmL", "rpmR",
                    "copDx", "copDy"] + ["replay_" + c for c in cols[1:]])
        for r, o in zip(ride.rows, rep):
            w.writerow([r["time_ms"], r["mode"], r["speed"], r["turn"], r["targetL"], r["targetR"], r["rpmL"],
                        r["rpmR"], r["copDx"], r["copDy"]] + [o[c] for c in cols[1:]])
    print(f"\nwrote {path}")


def print_limits():
    print("\nLimits: open loop. His recorded leans and the wheel speeds the chair really had go in "
          "unchanged; a different setting would have moved the chair, and his body, differently. Use it to "
          "rank settings on the leans he made and to catch a setting that is unstable on its face, not to "
          "predict feel. Compensation (braking/launch/turn) changes feed on the chair's own acceleration: "
          "trust those only for the first few hundred ms of a manoeuvre.")


if __name__ == "__main__":
    sys.exit(main())
