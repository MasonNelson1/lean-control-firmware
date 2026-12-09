r"""Chair twin, shared pieces: building the twin for a firmware tree, finding the
SD logs, and the open-loop replay through the real main.cpp.

The command line is tools\twin.py; this module is what it and the fit scripts
import. See tools/twin/README.md.
"""
import csv
import math
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
import io

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import run_tests  # noqa: E402

TWIN_DIR = os.path.join(ROOT, "tools", "twin")
OUT_DIR = os.path.join(ROOT, ".pio", "twin")
PARAMS_DIR = os.path.join(TWIN_DIR, "params")

# The builds of 2026-12-08 by name: SD stamp -> commit (stamps checked against
# tools/build_stamp.py's hash of src/ at each commit).
BUILDS = {
    "game": "ccbcb85",    # 8512b7dc, the game build (LEAN0002-0009; Brian in 0004-0008 by seat load)
    "prefix": "e0a1ccd",  # d6b316b9, before the evening's fixes (LEAN0015)
    "fixes2": "34ff218",  # a69129e3, RIDDEN (LEAN0018, 0019)
    "fixes3": "3c19b6b",  # d655fff7, RIDDEN (LEAN0022, 0024, 0025): on the chair when it broke
    "fixes4": "08b5a87",  # 8e59064c, never ridden: forward command low-passed in a far side lean
    "fixes5": "393569b",  # dd6f847c, never ridden: reverse curve exponent 1.2
    "fixes6": "d7a8829",  # 9801e1cb, never ridden: pivot lead limit 30, tuning generation 5
}
STAMPS = {"8512b7dc": "game", "d6b316b9": "prefix", "a69129e3": "fixes2", "d655fff7": "fixes3", "8e59064c": "fixes4", "dd6f847c": "fixes5", "9801e1cb": "fixes6"}

SOURCES_TWIN = ["tools/twin/twin_main.cpp", "tools/twin/twin_fw.cpp", "tools/twin/stubs/sd_store_stub.cpp"]


def sd_dir():
    """The SD logs (not in git): LEAN_SD_DIR, this checkout's logs/sd, else the main checkout's."""
    cands = [os.environ.get("LEAN_SD_DIR", ""), os.path.join(ROOT, "logs", "sd")]
    try:
        out = subprocess.run(["git", "worktree", "list", "--porcelain"], cwd=ROOT, capture_output=True, text=True).stdout
        for line in out.splitlines():
            if line.startswith("worktree "):
                cands.append(os.path.join(line[9:].strip(), "wheelchair-firmware", "logs", "sd"))
    except OSError:
        pass
    for c in cands:
        if c and os.path.isfile(os.path.join(c, "LEAN0022.csv")):
            return c
    raise SystemExit("SD logs not found: set LEAN_SD_DIR to the folder with LEAN0022.csv")


def firmware_tree(build=None, src=None):
    """(label, path of a src/ tree relative to ROOT). build: a name in BUILDS, a commit, or None = this checkout."""
    if src:
        p = os.path.abspath(src)
        return os.path.basename(os.path.dirname(p)) or "src", os.path.relpath(p, ROOT).replace("\\", "/")
    if not build or build in ("here", "working"):
        return "here", "src"
    rev = BUILDS.get(build, build)
    full = subprocess.run(["git", "rev-parse", "--short=7", rev], cwd=ROOT, capture_output=True, text=True).stdout.strip()
    if not full:
        raise SystemExit(f"unknown build or commit: {build}")
    dest = os.path.join(OUT_DIR, "trees", full)
    if not os.path.isdir(os.path.join(dest, "src")):
        data = subprocess.run(["git", "archive", full, "src"], cwd=ROOT, capture_output=True).stdout
        if not data:
            raise SystemExit(f"git archive {full} src failed")
        tmp = dest + ".tmp"
        shutil.rmtree(tmp, ignore_errors=True)
        os.makedirs(tmp)
        with tarfile.open(fileobj=io.BytesIO(data)) as t:
            t.extractall(tmp)
        shutil.rmtree(dest, ignore_errors=True)
        os.replace(tmp, dest)
    return build, os.path.relpath(os.path.join(dest, "src"), ROOT).replace("\\", "/")


def build(build=None, src=None, quiet=False):
    """Compiles the twin against a firmware src/ tree. Cached on every file it reaches."""
    label, tree = firmware_tree(build, src)
    cxx, kind = run_tests.pick_compiler(None)
    if not cxx:
        raise SystemExit("No C++ compiler. On Windows: uv tool install ziglang")
    os.makedirs(OUT_DIR, exist_ok=True)
    flags = ["-std=c++17", "-O2", *run_tests.EXTRA_FLAGS[kind]]
    incs = ["tools/twin/stubs", tree]
    fw = [f"{tree}/ModeStateMachine.cpp"]
    for sub in ("driveModes", "config", "telemetry"):
        d = os.path.join(ROOT, tree, sub)
        fw += sorted(f"{tree}/{sub}/{f}" for f in os.listdir(d) if f.endswith(".cpp"))
    sources = SOURCES_TWIN + fw
    key, _ = run_tests.cache_key(run_tests.compiler_id(cxx), flags, incs, sources)
    tag = key[:12]
    exe = os.path.join(OUT_DIR, f"twin-{tag}{run_tests.EXE}")
    if os.path.isfile(exe):
        return exe
    if not quiet:
        print(f"building the twin for {label} ({tree}) ...", file=sys.stderr)
    cmd = [*cxx, *flags, *[a for d in incs for a in ("-I", d)], *sources, "-o", exe]
    p = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if p.returncode:
        raise SystemExit("the twin did not compile against " + tree + ":\n" + p.stdout + p.stderr)
    return exe


# ---------------------------------------------------------------- rides
def ride(name):
    """A lean_replay Ride (rows, events, the build's settings) for LEAN00xx."""
    import lean_replay
    path = name if os.path.isfile(name) else os.path.join(sd_dir(), name if name.endswith(".csv") else name + ".csv")
    return lean_replay.Ride(path)


# Settings the twin's firmware gets from a ride (the rest of lean_replay's are replay-only).
REPLAY_ONLY = {"frameLag", "speedLimit", "revKnee", "revExponent", "revMax", "sideTau", "sideStart", "sideFull",
               "reverseSteer"}
MODE_NUM = {"LEAN": 0, "REMOTE": 1, "DISARM": 2, "ASSIST": 3}


def _s(v):
    return "nan" if v is None or (isinstance(v, float) and math.isnan(v)) else repr(float(v))


def write_replay_input(rd, path):
    """The twin's replay input for a Ride (tools/twin/replay.h)."""
    with open(path, "w", encoding="utf-8") as f:
        f.write(f"K,{rd.knob_ms}\n")
        for name, value in rd.settings.items():
            if name not in REPLAY_ONLY:
                f.write(f"P,{name},{value}\n")
        events = sorted(rd.events, key=lambda e: e[0])
        ei = 0
        mode = None
        for r in rd.rows:
            t = r["time_ms"]
            while ei < len(events) and events[ei][0] <= t:
                ms, kind, vals = events[ei]
                if kind == "C":
                    f.write(",".join(["C", str(ms), *vals]) + "\n")
                elif kind == "R":
                    f.write(f"Q,{ms},reachForward,{vals[0]}\nQ,{ms},reachBack,{vals[1]}\n"
                            f"Q,{ms},reachLeft,{vals[2]}\nQ,{ms},reachRight,{vals[3]}\n")
                ei += 1
            m = MODE_NUM.get(r["mode"], 2)
            if m != mode:
                f.write(f"M,{t},{m}\n")
                mode = m
            f.write("S,%d,%d,%d,%d,%d,%s,%s,%d,%d,%s,%s,%s,%s,%s,%s\n" % (
                t, r["rawF"], r["rawB"], r["rawL"], r["rawR"], _s(r["rpmL"]), _s(r["rpmR"]), r["ageL"], r["ageR"],
                _s(r["motorL"]), _s(r["motorR"]), _s(r["dutyL"]), _s(r["dutyR"]), _s(r["yawL"]), _s(r["yawR"])))


def replay(exe, rd, overrides=None, lag=None):
    """Runs the ride open loop through the twin's firmware. Returns (rows, ticks)."""
    work = os.path.join(OUT_DIR, "work")
    os.makedirs(work, exist_ok=True)
    inp = os.path.join(work, rd.name + ".replay.in")
    write_replay_input(rd, inp)
    fd, out = tempfile.mkstemp(prefix=rd.name + ".", suffix=".csv", dir=work)
    os.close(fd)
    lag = rd.settings.get("frameLag", "2.5") if lag is None else lag
    args = [f"{k}={v}" for k, v in (overrides or {}).items()]
    p = subprocess.run([exe, "replay", inp, out, str(lag), *args], capture_output=True, text=True)
    if p.returncode:
        raise SystemExit(p.stderr.strip() or f"twin replay failed ({p.returncode})")
    with open(out, newline="") as f:
        rows = []
        for r in csv.DictReader(f):
            rows.append({k: (v if k in ("kindL", "kindR") else float(v)) for k, v in r.items()})
    ticks = []
    with open(out + ".ticks") as f:
        for line in f:
            t, kl, vl, kr, vr = line.strip().split(",")
            ticks.append((int(t), int(kl), float(vl), int(kr), float(vr)))
    os.remove(out)
    os.remove(out + ".ticks")
    return rows, ticks
