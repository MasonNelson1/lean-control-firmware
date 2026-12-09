r"""Pick which control options the firmware is built with (src/options.h), by name.

    python -X utf8 tools\options_select.py list        # the named combinations
    python -X utf8 tools\options_select.py D+B         # write that selection into src/options.h,
                                                       # print its build stamp and the flash_target.json to use
    python -X utf8 tools\options_select.py show        # what src/options.h selects now, and its stamp
    python -X utf8 tools\options_select.py --check     # build every named combination with pio (compile only),
                                                       # check each stamp, and check the refused ones fail;
                                                       # src/options.h is put back as it was

The four lines it writes are always written the same way, so a combination has
one build stamp (tools/build_stamp.py hashes every file in src/). The stamps are
in docs/tuning-options/COMBINATIONS.md; the Flash button (tools/flash.py) refuses
to upload a folder that builds a different stamp from the one in
tools/flash_target.json. Nothing here uploads, or opens a port.
"""
import hashlib
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SRC = os.path.join(ROOT, "src")
OPTIONS = os.path.join(SRC, "options.h")

# name -> (A rung or -1, B, C, D, what it is for). The order is the doc's table.
COMBOS = {
    "off": (-1, False, False, False, "charles/mason-fixes-6 plus the save fix: the baseline every option compares against"),
    "A1": (1, False, False, False, "Option A rung 1: save fix, fixes 4 + 5, lead limit back to 10"),
    "A3": (3, False, False, False, "Option A rung 3, A's pick: + lead 30, drift 10, forward smoothing 0.08 s saved"),
    "D": (-1, False, False, True, "Option D alone: the rider-intent estimator on mason-fixes-6"),
    "A3+C": (3, False, True, False, "A's pick with C's yaw turn layer (A's lead 30 unused under C)"),
    "D+C": (-1, False, True, True, "intent estimator and yaw turn layer"),
    "D+B": (-1, True, False, True, "intent estimator and Teensy torque loop. BENCH FIRST"),
    "D+B+C": (-1, True, True, True, "all three new layers: what is asked (D), how fast it spins (C), how the wheels obey (B). BENCH FIRST"),
    "B": (-1, True, False, False, "Option B alone: Teensy torque loop on mason-fixes-6. BENCH FIRST"),
    "C": (-1, False, True, False, "Option C alone: yaw turn layer on mason-fixes-6"),
}
# Refused by static_asserts in src/options.h; --check makes sure they still are.
REFUSED = {
    "D+A0": (0, False, False, True),
    "D+A1": (1, False, False, True),
    "D+A4": (4, False, False, True),
}

LINE_RE = {
    "A": re.compile(r"^constexpr int A_RUNG = [^;]*;", re.M),
    "B": re.compile(r"^constexpr bool B_TORQUE = [^;]*;", re.M),
    "C": re.compile(r"^constexpr bool C_YAW = [^;]*;", re.M),
    "D": re.compile(r"^constexpr bool D_INTENT = [^;]*;", re.M),
}


def b(v):
    return "true" if v else "false"


def render(text, a, bt, c, d):
    """src/options.h's text with the four selection lines set; everything else untouched."""
    new = {"A": f"constexpr int A_RUNG = {a};", "B": f"constexpr bool B_TORQUE = {b(bt)};",
           "C": f"constexpr bool C_YAW = {b(c)};", "D": f"constexpr bool D_INTENT = {b(d)};"}
    for k, rx in LINE_RE.items():
        if len(rx.findall(text)) != 1:
            raise SystemExit(f"src/options.h: expected one '{rx.pattern}' line")
        text = rx.sub(new[k], text)
    return text


def current(text):
    vals = []
    for k, rx in LINE_RE.items():
        m = rx.search(text)
        rhs = m.group(0).split("=", 1)[1].strip(" ;")
        vals.append(int(rhs) if k == "A" else rhs == "true")
    return tuple(vals)


def stamp(options_text=None):
    """The stamp tools/build_stamp.py would write, with src/options.h replaced by options_text."""
    h = hashlib.sha1()
    for root, dirs, files in sorted(os.walk(SRC)):
        dirs.sort()
        for f in sorted(files):
            if f == "build_stamp.h" or not f.endswith((".h", ".cpp", ".c")):
                continue
            p = os.path.join(root, f)
            h.update(os.path.relpath(p, SRC).replace(os.sep, "/").encode())
            data = open(p, "rb").read()
            if options_text is not None and os.path.abspath(p) == os.path.abspath(OPTIONS):
                data = options_text.encode("utf-8")
            h.update(data)
    return "%08x" % int(h.hexdigest()[:8], 16)


def read():
    with open(OPTIONS, encoding="utf-8", newline="") as f:
        return f.read()


def write(text):
    with open(OPTIONS, "w", encoding="utf-8", newline="") as f:
        f.write(text)


def name_of(vals):
    for n, v in COMBOS.items():
        if v[:4] == vals:
            return n
    return None


def flash_target(name, st):
    return {"dir": ROOT.replace("\\", "/"), "expect": st, "what": f"options {name}: {COMBOS[name][4]}"}


def pio():
    import shutil
    found = shutil.which("pio")
    if found:
        return found
    guess = os.path.join(os.path.expanduser("~"), ".local", "bin", "pio.exe")
    return guess if os.path.exists(guess) else "pio"


def built_stamp():
    m = re.search(r"BUILD_STAMP 0x([0-9a-fA-F]+)", open(os.path.join(SRC, "build_stamp.h"), encoding="utf-8").read())
    return m.group(1).lower() if m else None


def check():
    original = read()
    rows, ok = [], True
    try:
        for n, v in list(COMBOS.items()) + [(k, (*r, "")) for k, r in REFUSED.items()]:
            text = render(original, *v[:4])
            write(text)
            r = subprocess.run([pio(), "run"], cwd=ROOT, capture_output=True, text=True)
            want = stamp(text)
            refused = n in REFUSED
            if refused:
                good = r.returncode != 0 and "options.h:" in (r.stdout + r.stderr)
                rows.append((n, "refused" if good else "BUILT (should be refused)", "-", good))
            else:
                got = built_stamp() if r.returncode == 0 else None
                good = r.returncode == 0 and got == want
                rows.append((n, "yes" if r.returncode == 0 else "NO", got or want, good))
                if r.returncode != 0:
                    print("\n".join((r.stdout + r.stderr).splitlines()[-20:]))
            ok &= good
            print(f"{n:7s} {rows[-1][1]:28s} {rows[-1][2]}  {'ok' if good else 'FAIL'}", flush=True)
    finally:
        write(original)
        subprocess.run([pio(), "run"], cwd=ROOT, capture_output=True, text=True)  # build_stamp.h back to the tree's
    print("OPTIONS CHECK " + ("OK" if ok else "FAILED"))
    return 0 if ok else 1


def main(argv):
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    cmd = argv[0]
    if cmd == "list":
        for n, v in COMBOS.items():
            print(f"{n:7s} A={v[0]:2d} B={int(v[1])} C={int(v[2])} D={int(v[3])}  {stamp(render(read(), *v[:4]))}  {v[4]}")
        return 0
    if cmd == "show":
        vals = current(read())
        n = name_of(vals) or "(not a named combination)"
        print(f"{n}: A={vals[0]} B={int(vals[1])} C={int(vals[2])} D={int(vals[3])} stamp {stamp()}")
        return 0
    if cmd == "--check":
        return check()
    if cmd not in COMBOS:
        print(f"unknown combination {cmd!r}; one of: {', '.join(COMBOS)}")
        return 2
    text = render(read(), *COMBOS[cmd][:4])
    write(text)
    st = stamp(text)
    print(f"src/options.h now selects {cmd}. Build stamp {st}.")
    print("tools/flash_target.json in the main checkout:")
    print(json.dumps(flash_target(cmd, st), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
