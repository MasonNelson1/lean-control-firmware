r"""Runs every host-side test, fast: native firmware tests (C++), laptop tools
tests (Python), dashboard JS tests (node) and dashboard Python tests. No
hardware needed. Works natively on Windows and on Linux/WSL.

    python -X utf8 tools\run_tests.py              # everything
    python -X utf8 tools\run_tests.py native       # just the C++ tests
    python -X utf8 tools\run_tests.py tools        # just the laptop tools (tools/tests)
    python -X utf8 tools\run_tests.py viewer       # just the dashboard tests
    python -X utf8 tools\run_tests.py options      # pio-build every named option combination (src/options.h;
                                                   # tools/options_select.py --check, a few minutes; not in "all")
    python -X utf8 tools\run_tests.py --changed    # only what uncommitted changes (git diff HEAD) touch
    python -X utf8 tools\run_tests.py --changed --since origin/main   # ... or everything since origin/main
    python -X utf8 tools\run_tests.py -j 4         # at most 4 jobs at once (default: CPU count)

Compiler: on Windows, zig's bundled clang (`uv tool install ziglang`, no admin,
no MinGW/MSVC needed). On Linux, g++ (as before), else clang++, else zig.
Override with --cxx "clang++" or the LEAN_CXX environment variable.

A test is only recompiled when its inputs change: the cache key hashes the
compiler, the flags, the test's sources and every header they reach through
#include (resolved against the test's include dirs, conditionals ignored, so
it over-includes rather than misses). Binaries and logs live in
.pio/native-tests-win (Windows) or .pio/native-tests (elsewhere).

Viewer Python: VIEWER_PYTHON, else debugViewer/.venv-win (Windows; created
with uv from debugViewer/requirements.txt if missing), else
~/.venvs/lean-viewer or debugViewer/.venv (Linux).
"""
import argparse
import concurrent.futures
import glob
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import threading
import time

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
WINDOWS = os.name == "nt"
OUT = os.path.join(ROOT, ".pio", "native-tests-win" if WINDOWS else "native-tests")
EXE = ".exe" if WINDOWS else ""
WARNINGS = ["-std=c++17", "-Wall", "-Wextra", "-Werror"]
RUN_TIMEOUT = 120  # seconds per test binary; they finish in well under 1 s

# ---------------------------------------------------------------- the tests
# Mirrors the old run-tests.sh table. Paths are relative to wheelchair-firmware/.
CONFIG_SRC = ["src/config/Registry.cpp", "src/config/Persistence.cpp", "src/config/Protocol.cpp"]
SETTINGS_SRC = ["src/config/DriveSettings.cpp", *CONFIG_SRC]
# lean_stubs supplies Arduino.h (pins, analogRead); config_stubs supplies EEPROM.h.
LEAN_INC = ["tests/native/lean_stubs", "tests/native/config_stubs", "src"]
LEAN_SRC = ["src/driveModes/LeanDriveMode.cpp", "src/driveModes/lean_layout.cpp"]
TELEMETRY_SRC = ["src/telemetry/Telemetry.cpp", "src/telemetry/TelemetryFrame.cpp"]
# vesc_stubs supplies Arduino.h (millis, Serial1) and FlexCAN_T4.h (records frames).
VESC_INC = ["tests/native/vesc_stubs", "tests/native", "src"]

NATIVE = [  # (name, include dirs, sources)
    ("config_exhaustive", ["src"], ["tests/native/config_exhaustive_test.cpp", *CONFIG_SRC]),
    ("config", ["tests/native/config_stubs", "src"], ["tests/native/config_test.cpp", *CONFIG_SRC]),
    ("drive_settings", LEAN_INC, ["tests/native/drive_settings_test.cpp", *SETTINGS_SRC]),
    ("drive_knobs", ["src"], ["tests/native/drive_knobs_test.cpp"]),
    ("rpm_setpoint_pid", ["src"], ["tests/native/rpm_setpoint_pid_test.cpp"]),
    ("stop_band_guard", ["src"], ["tests/native/stop_band_guard_test.cpp"]),
    ("torque_loop", ["src", "tests/native"], ["tests/native/torque_loop_test.cpp"]),
    ("turn_brake_hold", ["src"], ["tests/native/turn_brake_hold_test.cpp"]),
    ("spin_exit", ["src"], ["tests/native/spin_exit_test.cpp"]),
    ("mode_state_machine", ["src"], ["tests/native/mode_state_machine_test.cpp", "src/ModeStateMachine.cpp"]),
    ("bench_test", ["src"], ["tests/native/bench_test_test.cpp"]),
    ("regen_limit", ["src", "tests/native"], ["tests/native/regen_limit_test.cpp"]),
    ("button_guard", ["src"], ["tests/native/button_guard_test.cpp", "src/ModeStateMachine.cpp"]),
    ("gyro_yaw", ["src"], ["tests/native/gyro_yaw_test.cpp"]),
    ("yaw_turn", ["src"], ["tests/native/yaw_turn_test.cpp"]),
    ("sd_log", ["src"], ["tests/native/sd_log_test.cpp"]),
    ("sd_logger", ["src"], ["tests/native/sd_logger_test.cpp"]),
    ("bt_log", ["src"], ["tests/native/bt_log_test.cpp"]),
    ("telemetry", ["tests/native/telemetry_stubs", "src"],
     ["tests/native/telemetry_test.cpp", "src/telemetry/TelemetryFrame.cpp", "src/telemetry/Telemetry.cpp"]),
    ("lean_normalization", LEAN_INC, ["tests/native/lean_normalization_test.cpp", *LEAN_SRC, *SETTINGS_SRC]),
    ("dynamic_calibration", LEAN_INC, ["tests/native/dynamic_calibration_test.cpp", *LEAN_SRC, *SETTINGS_SRC]),
    ("corner_layout", LEAN_INC, ["tests/native/corner_layout_test.cpp", *LEAN_SRC, *SETTINGS_SRC]),
    ("corner_calibration", LEAN_INC, ["tests/native/corner_calibration_test.cpp", *LEAN_SRC, *SETTINGS_SRC]),
    ("brake_lean_comp", LEAN_INC, ["tests/native/brake_lean_comp_test.cpp", *LEAN_SRC, *SETTINGS_SRC]),
    ("lean_intent", LEAN_INC, ["tests/native/lean_intent_test.cpp", *LEAN_SRC, *SETTINGS_SRC]),
    ("side_forward", ["src"], ["tests/native/side_forward_test.cpp", "src/driveModes/lean_layout.cpp"]),
    ("plus_golden", LEAN_INC, ["tests/native/plus_golden_test.cpp", *LEAN_SRC, *SETTINGS_SRC]),
    ("vesc_decode", ["src"], ["tests/native/vesc_decode_test.cpp"]),
    ("vesc_monitor", VESC_INC, ["tests/native/vesc_monitor_test.cpp", *TELEMETRY_SRC]),
    ("vesc_patch", VESC_INC, ["tests/native/vesc_patch_test.cpp", *TELEMETRY_SRC]),
]
# tools/tests/test_bench_report.py compiles this against src/, so src changes reach the tools tests.
BENCH_EMIT = (["src"], ["tools/tests/bench_emit.cpp"])
# Likewise tools/tests/test_sd_log.py and the SD card log format (src/sd_log.h).
SD_EMIT = (["src"], ["tools/tests/sd_emit.cpp"])
# And tools/tests/test_twin.py builds the chair twin against src/main.cpp and everything it reaches.
TWIN = (["tools/twin/stubs", "src"], ["tools/twin/twin_main.cpp", "tools/twin/twin_fw.cpp",
                                      "tools/twin/stubs/sd_store_stub.cpp", "src/ModeStateMachine.cpp",
                                      "src/driveModes/LeanDriveMode.cpp", "src/driveModes/lean_layout.cpp",
                                      "src/driveModes/RemoteDriveMode.cpp", *SETTINGS_SRC, *TELEMETRY_SRC])
# And tools/tests/test_lean_replay.py builds the lean replay against the firmware's lean code.
LEAN_REPLAY = (["tests/native/lean_stubs", "tests/native/config_stubs", "src"], ["tools/lean_replay/lean_replay.cpp",
               *LEAN_SRC, *SETTINGS_SRC])
# Editing the runner itself reruns everything under --changed.
RUNNER_FILES = {"tools/run_tests.py", "run-tests.sh"}


# ---------------------------------------------------------------- compiler
def find_zig():
    """zig.exe from the ziglang package: this Python, a uv tool, or PATH."""
    try:
        import ziglang  # noqa: F401  (pip install ziglang into this Python)
        exe = os.path.join(os.path.dirname(ziglang.__file__), "zig" + EXE)
        if os.path.isfile(exe):
            return exe
    except ImportError:
        pass
    tool_dirs = [os.environ.get("UV_TOOL_DIR", "")]
    if WINDOWS:
        tool_dirs.append(os.path.join(os.environ.get("APPDATA", ""), "uv", "tools"))
    else:
        tool_dirs.append(os.path.join(os.environ.get("XDG_DATA_HOME", os.path.expanduser("~/.local/share")), "uv", "tools"))
    for d in filter(None, tool_dirs):
        for exe in glob.glob(os.path.join(d, "ziglang", "*", "*", "ziglang", "zig" + EXE)) + \
                glob.glob(os.path.join(d, "ziglang", "*", "site-packages", "ziglang", "zig" + EXE)):
            return exe
    return shutil.which("zig")


def pick_compiler(override):
    """Returns (argv prefix, kind). kind picks clang-specific flag tweaks."""
    if override:
        argv = shlex.split(override)
        kind = "zig" if os.path.basename(argv[0]).lower().startswith("zig") else \
            "clang" if "clang" in argv[0] else "gcc"
        return argv, kind
    if sys.platform == "darwin" and shutil.which("clang++"):
        return [shutil.which("clang++")], "clang"
    if not WINDOWS:
        for name, kind in (("g++", "gcc"), ("clang++", "clang")):
            if shutil.which(name):
                return [shutil.which(name)], kind
    zig = find_zig()
    if zig:
        return [zig, "c++"], "zig"
    for name, kind in (("g++", "gcc"), ("clang++", "clang")):  # e.g. MinGW / LLVM on PATH
        if shutil.which(name):
            return [shutil.which(name)], kind
    return None, None


# Flags on top of WARNINGS, so a test means the same thing here as under g++ on Linux:
#  -fno-sanitize=undefined  zig's clang turns on UBSan (trap mode) in unoptimised builds; g++ doesn't.
#  -ffp-contract=off        zig targets this CPU and would fuse a*b+c into FMA; g++'s
#                           baseline x86-64 has no FMA, and plus_golden hashes exact float bits.
EXTRA_FLAGS = {"gcc": [], "clang": ["-ffp-contract=off"], "zig": ["-fno-sanitize=undefined", "-ffp-contract=off"]}
# The Windows C runtime's logf/powf round differently from glibc's in the last
# bit; this links glibc's (Arm optimized-routines) versions into every native
# test on Windows. See the file for details.
HOST_LIBM = ["tests/native/host_libm/glibc_logf_powf.cpp"] if WINDOWS or sys.platform == "darwin" else []


def compiler_id(argv):
    exe = argv[0]
    try:
        st = os.stat(exe)
        return f"{os.path.abspath(exe)}|{st.st_size}|{int(st.st_mtime)}|{' '.join(argv[1:])}"
    except OSError:
        return " ".join(argv)


# ---------------------------------------------------------------- dependencies
INCLUDE_RE = re.compile(rb'^[ \t]*#[ \t]*include[ \t]*([<"])([^>"\r\n]+)[>"]', re.M)
_file_cache = {}
_file_lock = threading.Lock()


def _read(path):
    with _file_lock:
        if path in _file_cache:
            return _file_cache[path]
    try:
        with open(os.path.join(ROOT, path), "rb") as f:
            data = f.read()
    except OSError:
        data = None
    with _file_lock:
        _file_cache[path] = data
    return data


def rel(path):
    return os.path.relpath(os.path.normpath(path), ROOT).replace("\\", "/")


def closure(sources, incdirs):
    """Every repo file the sources reach via #include, plus quoted includes not found."""
    found, missing, stack = {}, set(), list(sources)
    while stack:
        path = stack.pop()
        if path in found:
            continue
        data = _read(path)
        found[path] = data
        if data is None:
            missing.add(path)
            continue
        for kind, name in INCLUDE_RE.findall(data):
            name = name.decode("utf-8", "replace").strip()
            dirs = ([os.path.dirname(path)] if kind == b'"' else []) + incdirs
            for d in dirs:
                cand = rel(os.path.join(ROOT, d, name))
                if not cand.startswith("..") and os.path.isfile(os.path.join(ROOT, cand)):
                    stack.append(cand)
                    break
            else:
                if kind == b'"':
                    missing.add(name)
    return found, missing


def cache_key(cxx_id, flags, incdirs, sources):
    files, missing = closure(sources, incdirs)
    h = hashlib.sha256()
    h.update(json.dumps([cxx_id, flags, incdirs, sources, sorted(missing)]).encode())
    for path in sorted(files):
        h.update(path.encode() + b"\0" + hashlib.sha256(files[path] or b"<missing>").digest())
    return h.hexdigest(), set(files)


# ---------------------------------------------------------------- jobs
class Result:
    def __init__(self, name, ok, seconds, note="", output=""):
        self.name, self.ok, self.seconds, self.note, self.output = name, ok, seconds, note, output


def excerpt(text, limit=20):
    lines = text.rstrip().splitlines()
    if len(lines) > limit:  # the head says what ran, the tail says what broke
        lines = lines[: limit // 2] + [f"... ({len(lines) - limit} lines skipped)"] + lines[-limit // 2:]
    return "\n".join("    " + line for line in lines)


def native_job(name, incdirs, sources, cxx, flags, cxx_id):
    start = time.monotonic()
    exe = os.path.join(OUT, name + EXE)
    key_file = os.path.join(OUT, name + ".key")
    key, _ = cache_key(cxx_id, flags, incdirs, sources)
    cached = os.path.isfile(exe) and os.path.isfile(key_file) and open(key_file).read() == key
    if not cached:
        if os.path.exists(key_file):
            os.remove(key_file)
        cmd = [*cxx, *flags, *[a for d in incdirs for a in ("-I", d)], *sources, "-o", exe]
        p = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                           encoding="utf-8", errors="replace")
        with open(os.path.join(OUT, name + ".compile.log"), "w", encoding="utf-8") as f:
            f.write(p.stdout)
        if p.returncode != 0:
            return Result(name, False, time.monotonic() - start, "COMPILE FAILED", p.stdout)
        with open(key_file, "w") as f:
            f.write(key)
    try:
        p = subprocess.run([exe], cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                           encoding="utf-8", errors="replace", timeout=RUN_TIMEOUT)
        out, code = p.stdout, p.returncode
    except subprocess.TimeoutExpired as e:
        out, code = (e.stdout or "") if isinstance(e.stdout, str) else "", f"timeout after {RUN_TIMEOUT}s"
    with open(os.path.join(OUT, name + ".log"), "w", encoding="utf-8") as f:
        f.write(out)
    seconds = time.monotonic() - start
    if code != 0:
        return Result(name, False, seconds, f"FAIL (exit {code})", out)
    last = out.strip().splitlines()[-1] if out.strip() else ""
    return Result(name, True, seconds, ("cached build" if cached else "built") + (f"; {last}" if last else ""))


def command_job(name, cmd, cwd, summary_re, env=None, log=None):
    start = time.monotonic()
    try:
        p = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                           encoding="utf-8", errors="replace", env=env)
        out, code = p.stdout, p.returncode
    except OSError as e:
        out, code = str(e), "not started"
    with open(os.path.join(OUT, (log or name) + ".log"), "w", encoding="utf-8") as f:
        f.write(out)
    seconds = time.monotonic() - start
    summary = " ".join(m.group(0).strip() for m in re.finditer(summary_re, out, re.M))
    if code != 0:
        return Result(name, False, seconds, f"FAIL (exit {code})", out)
    if re.search(r"^OK \(skipped=", out, re.M):
        summary += " " + re.search(r"^OK \(skipped=\d+\)", out, re.M).group(0)
    return Result(name, True, seconds, summary)


def tools_job(cxx, kind):
    env = dict(os.environ)
    if cxx:  # test_bench_report.py builds tools/tests/bench_emit.cpp with $CXX
        env["CXX"] = shlex.join([cxx[0].replace("\\", "/"), *cxx[1:], *EXTRA_FLAGS[kind]])
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    return command_job("tools-python", [sys.executable, "-X", "utf8", "-B", "-m", "unittest", "discover",
                                        "-s", "tools/tests"], ROOT, r"^Ran \d+ tests? in [\d.]+s", env)


def node_exe():
    if WINDOWS:
        default = r"C:\Program Files\nodejs\node.exe"
        return shutil.which("node") or (default if os.path.isfile(default) else None)
    return shutil.which("node")


def viewer_js_job():
    viewer = os.path.join(ROOT, "debugViewer")
    node = node_exe()
    if not node:
        return Result("viewer-js", False, 0, "FAIL (node not found)")
    if not os.path.isdir(os.path.join(viewer, "node_modules")):
        npm = shutil.which("npm.cmd" if WINDOWS else "npm") or "npm"
        p = subprocess.run([npm, "ci", "--silent"], cwd=viewer, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
        if p.returncode != 0:
            return Result("viewer-js", False, 0, "FAIL (npm ci)", p.stdout)
    files = sorted(rel(f)[len("debugViewer/"):] for f in glob.glob(os.path.join(viewer, "tests", "*.test.cjs")))
    return command_job("viewer-js", [node, "--test", *files], viewer, r"^(#|ℹ) (pass|fail) \d+")  # TAP (node 22) or spec (node 24)


def viewer_python():
    """A Python with debugViewer/requirements.txt installed, or (None, why)."""
    viewer = os.path.join(ROOT, "debugViewer")
    candidates = [os.environ.get("VIEWER_PYTHON", ""), sys.executable]
    if WINDOWS:
        candidates += [os.path.join(viewer, ".venv-win", "Scripts", "python.exe"),
                       os.path.join(viewer, ".venv", "Scripts", "python.exe")]
    else:
        candidates += [os.path.expanduser("~/.venvs/lean-viewer/bin/python"),
                       os.path.join(viewer, ".venv", "bin", "python")]
    for py in filter(None, candidates):
        if os.path.isfile(py) and subprocess.run([py, "-c", "import fastapi"], capture_output=True).returncode == 0:
            return py, ""
    if WINDOWS and shutil.which("uv"):  # one-time setup, ~10 s with uv's cache
        venv = os.path.join(viewer, ".venv-win")
        py = os.path.join(venv, "Scripts", "python.exe")
        steps = [["uv", "venv", "--quiet", "--allow-existing", venv],
                 ["uv", "pip", "install", "--quiet", "--python", py, "-r", os.path.join(viewer, "requirements.txt")]]
        for step in steps:
            p = subprocess.run(step, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                               encoding="utf-8", errors="replace")
            if p.returncode != 0:
                return None, "creating debugViewer/.venv-win failed:\n" + p.stdout
        return py, "created debugViewer/.venv-win"
    return None, "no Python env with debugViewer/requirements.txt; set VIEWER_PYTHON"


def viewer_py_job():
    start = time.monotonic()
    py, why = viewer_python()
    if not py:
        return Result("viewer-python", False, time.monotonic() - start, "SKIPPED", why)
    r = command_job("viewer-python", [py, "-X", "utf8", "-B", "-m", "unittest", "discover", "-s", "debugViewer/tests"],
                    ROOT, r"^Ran \d+ tests? in [\d.]+s")
    r.seconds = time.monotonic() - start
    if why:
        r.note = f"{r.note} ({why})"
    return r


# ---------------------------------------------------------------- --changed
def git_lines(*args):
    p = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    return [line.strip() for line in p.stdout.splitlines() if line.strip()] if p.returncode == 0 else None


def changed_files(since):
    """Paths (relative to wheelchair-firmware/) that differ from `since` (HEAD:
    uncommitted edits only; e.g. origin/main: also every commit after it), plus
    untracked files."""
    tracked = git_lines("diff", "--name-only", "--relative", since)
    if tracked is None:
        sys.exit(f"--changed: git diff {since} failed (not a git checkout, or unknown ref?)")
    files = set(tracked) | set(git_lines("ls-files", "--others", "--exclude-standard") or [])
    return {f.replace("\\", "/") for f in files}


# ---------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("suite", nargs="?", default="all", choices=["native", "tools", "viewer", "options", "all"])
    ap.add_argument("--changed", action="store_true", help="only tests affected by uncommitted changes (vs HEAD)")
    ap.add_argument("--since", metavar="REF", help="with --changed: compare against REF instead of HEAD, "
                    "so commits after REF count too (e.g. --since origin/main)")
    ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 4)
    ap.add_argument("--cxx", default=os.environ.get("LEAN_CXX"), help='compiler command, e.g. "clang++"')
    args = ap.parse_args(argv)
    if args.suite == "options":
        # Compile only, with PlatformIO, one build per combination; src/options.h is put back after.
        return subprocess.call([sys.executable, "-X", "utf8", os.path.join(ROOT, "tools", "options_select.py"), "--check"])
    os.makedirs(OUT, exist_ok=True)
    t0 = time.monotonic()

    want = {"native", "tools", "viewer"} if args.suite == "all" else {args.suite}
    cxx, kind = pick_compiler(args.cxx) if want & {"native", "tools"} else (None, None)
    if "native" in want and not cxx:
        print("No C++ compiler. On Windows: uv tool install ziglang")
        return 2
    flags = WARNINGS + EXTRA_FLAGS.get(kind, [])
    cxx_id = compiler_id(cxx) if cxx else ""
    natives = [(n, i, [*s, *HOST_LIBM]) for n, i, s in NATIVE] if "native" in want else []

    if args.changed or args.since:
        changed = changed_files(args.since or "HEAD")
        affected = set()
        if changed & RUNNER_FILES:
            affected = {"native", "tools", "viewer"}
        native_hits = []
        for name, incdirs, sources in natives:
            deps = set(cache_key("", [], incdirs, sources)[1]) | set(sources)
            if "native" in affected or deps & changed or any(
                    (f.startswith(("src/", "tests/native/")) and not os.path.exists(os.path.join(ROOT, f))) for f in changed):
                native_hits.append((name, incdirs, sources))
        natives = native_hits
        bench_deps = (cache_key("", [], *BENCH_EMIT)[1] | cache_key("", [], *SD_EMIT)[1] |
                      cache_key("", [], *LEAN_REPLAY)[1] | cache_key("", [], *TWIN)[1])
        if any(f.startswith("tools/") for f in changed) or bench_deps & changed:
            affected.add("tools")
        if any(f.startswith("debugViewer/") for f in changed):
            affected.add("viewer")
        want &= affected | ({"native"} if natives else set())
        shown = sorted(changed)
        print(f"--changed: {len(changed)} file(s) changed"
              + (f" ({', '.join(shown[:6])}{', ...' if len(shown) > 6 else ''})" if shown else "")
              + f"; running {', '.join(sorted(want)) or 'nothing'}"
              + (f" ({len(natives)} native)" if "native" in want else ""))
        if not want:
            print("Nothing affected.")
            return 0

    if natives and "native" in want:
        print(f"compiler: {' '.join(os.path.basename(a) if i == 0 else a for i, a in enumerate(cxx))} "
              f"{' '.join(flags)}  (-j {args.jobs})")

    results, lock = [], threading.Lock()

    def report(r):
        with lock:
            results.append(r)
            print(f"{r.name:<22} {'ok' if r.ok else 'FAIL'} {r.seconds:5.1f}s  {r.note}", flush=True)
            if not r.ok and r.output:
                print(excerpt(r.output), flush=True)

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        futures = []
        # The slow, single-process suites go first so they overlap the compiles.
        if "viewer" in want:
            futures += [pool.submit(viewer_js_job), pool.submit(viewer_py_job)]
        if "tools" in want:
            futures.append(pool.submit(tools_job, cxx, kind))
        if "native" in want:
            futures += [pool.submit(native_job, n, i, s, cxx, flags, cxx_id) for n, i, s in natives]
        for f in concurrent.futures.as_completed(futures):
            try:
                report(f.result())
            except Exception as e:  # a runner bug shouldn't look like a pass
                report(Result("runner", False, 0, f"FAIL ({type(e).__name__})", repr(e)))

    failed = [r.name for r in results if not r.ok]
    print(f"\n{len(results) - len(failed)}/{len(results)} passed in {time.monotonic() - t0:.1f}s.", end=" ")
    print("All tests passed." if not failed else f"Problems: {' '.join(failed)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
