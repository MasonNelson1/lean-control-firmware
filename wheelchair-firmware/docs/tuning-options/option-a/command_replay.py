"""Option A: replay the FORWARD lean command from the logged seat reading.

    python -X utf8 docs/tuning-options/option-a/command_replay.py            # validate + reversal what-ifs

Open loop: the chair's logged wheel speeds drive the compensation, so a what-if
answers "what would the same body movement have asked for", not "what would the
chair then have done". Copies, in Python:
  brake_lean_comp.h shiftFor / Compensator (FilterTauS 0.09 s, fade 0.2-0.5 m/s)
  main.cpp launch shift (accel > 0, speed > -0.1 m/s, capped 4 m/s^2 and 1 in)
  lean_layout.cpp axisLean (dead zone, reach) and the response curve
  LeanDriveMode.cpp reverse exponent (LEAN_REVERSE_EXPONENT)
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lean_sd import load, med, L2R
import latency_budget as lb


def replay(rows, dz=0.25, reachF=1.88, reachB=1.59, expF=2.0, expB=2.0, brake=0.2, launch=0.2, tau=0.09,
           blend=None, fade=(0.2, 0.5)):
    """blend=(lowMS, highMS): the back exponent is expB at or under lowMS of forward
    rolling speed, expF at or over highMS, a straight line between (backward rolling
    counts as slow)."""
    out = []
    acc = 0.0
    prev = None
    for r in rows:
        v = 0.5 * (r["rpmL"] + r["rpmR"]) / L2R
        if prev is not None and r["t"] > prev[0]:
            dt = r["t"] - prev[0]
            s = max(-10.0, min((v - prev[1]) / dt, 10.0))
            acc += dt / (tau + dt) * (s - acc)
        prev = (r["t"], v)
        shift = 0.0
        if brake > 0 and acc < 0 and v > fade[0]:
            fw = min((v - fade[0]) / (fade[1] - fade[0]), 1.0)
            shift = min(brake * min(-acc, 4.0) * fw, 3.0)
        ls = min(launch * min(acc, 4.0), 1.0) if (acc > 0 and v > -0.1) else 0.0
        dy = r["copDy"] - shift + ls
        if dy != dy:  # nan
            out.append(0.0)
            continue
        R = reachF if dy >= 0 else reachB
        beyond = abs(dy) - dz
        frac = 0.0 if beyond <= 0 else min(beyond / (R - dz), 1.0)
        eb = expB
        if blend is not None:
            w = min(max((v - blend[0]) / (blend[1] - blend[0]), 0.0), 1.0)
            eb = expB + w * (expF - expB)
        s = frac ** (expF if dy >= 0 else eb)
        out.append(s if dy >= 0 else -s)
    return out


def validate(files=(18, 22, 24)):
    for f in files:
        rows = load(f)
        sp = replay(rows)
        err = [abs(a - r["speed"]) for a, r in zip(sp, rows) if r["mode"] == "LEAN" and abs(r["turn"]) < 0.05]
        big = sum(1 for e in err if e > 0.03)
        print("file %d: median |replay - logged speed| %.4f, %.1f%% of rows off by > 0.03 (n=%d)"
              % (f, med(err), 100.0 * big / max(1, len(err)), len(err)))


def reversal_whatifs(files=(15, 18, 19, 22, 24)):
    """For each reversal event, when does the replayed command first ask >= 5.2 RPM
    backward (the VESC dead band) and >= 0.5 m/s backward, under each variant."""
    variants = [
        ("as ridden (d655fff7)", dict()),
        ("rev exp 1.2 (fixes 5)", dict(expB=1.2)),
        ("rev exp 1.0", dict(expB=1.0)),
        ("exp 1.2 + dz 0.15", dict(expB=1.2, dz=0.15)),
        ("reachB 1.35 (fixes 3 intent)", dict(reachB=1.35)),
        ("exp 1.2 + reachB 1.35", dict(expB=1.2, reachB=1.35)),
        ("exp 1.2 + reachB 1.2", dict(expB=1.2, reachB=1.2)),
        ("exp 1.2 + brake 0.3", dict(expB=1.2, brake=0.3)),
        ("exp 1.2 + reachB 1.35 + dz .2", dict(expB=1.2, reachB=1.35, dz=0.2)),
        ("exp 1.0 + reachB 1.35", dict(expB=1.0, reachB=1.35)),
    ]
    events = []
    data = {}
    for f in files:
        rows = load(f)
        data[f] = rows
        events += [(f, e) for e in lb.reversals(rows, f)]
    print("\nReversals (n=%d): seconds from letting go of the forward lean until the ask" % len(events))
    print("%-32s %8s %8s %8s %10s" % ("variant", "ask>5RPM", "ask>16", "ask>32", "peak ask"))
    for name, kw in variants:
        t5, t16, t32, pk = [], [], [], []
        cache = {f: replay(data[f], **kw) for f in files}
        for f, e in events:
            rows = data[f]
            i = next(k for k, r in enumerate(rows) if r["t"] >= e["t"])
            j = lb.window(rows, i, 3.0)
            sp = cache[f]
            def tf(th):
                for q in range(i, j):
                    if -sp[q] * 155 >= th:
                        return rows[q]["t"] - rows[i]["t"]
                return None
            t5.append(tf(5.2))
            t16.append(tf(16))
            t32.append(tf(32))
            pk.append(-min(sp[i:j]) * 155)
        def s(xs):
            got = [x for x in xs if x is not None]
            return "%5.2f %2d" % (med(got), len(got)) if got else "  never"
        print("%-32s %8s %8s %8s %8.1f" % (name, s(t5), s(t16), s(t32), med(pk)))


if __name__ == "__main__":
    validate()
    reversal_whatifs()
