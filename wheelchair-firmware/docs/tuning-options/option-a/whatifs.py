"""Option A what-ifs that pick the settings (offline, from the SD logs).

    python -X utf8 docs/tuning-options/option-a/whatifs.py

1. Standstill hold (setting 134): peak ask of every movement from rest, split
   into real starts (the wheels then pass 20 RPM within 1.5 s) and asks that went
   nowhere, as ridden and with the reverse curve at 1.2 (fixes 5). The game
   (LEAN0003, no hold on that build) is included.
2. Forward smoother (settings 70-75): time for the command to leave the VESC dead
   band (5.2 RPM) and reach 16 RPM (0.5 m/s) after a step ask, per tuning.
3. Fixes 4 (forward command low-pass in a far side lean): forward-command jumps
   of more than 0.1 in one 21 ms row while |turn| >= 0.6, before and after.
"""
import os, sys, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lean_sd import load, med, L2R, Smoother
import latency_budget as lb


def reshape(speed, expB=1.2, expF=2.0):
    if speed >= 0:
        return speed
    return -((-speed) ** (1.0 / expF)) ** expB


def standstill(files=(3, 15, 18, 19, 22, 24)):
    real, nowhere = [], []
    for f in files:
        rows = load(f)
        i = 1
        while i < len(rows):
            r = rows[i]
            moving_ask = abs(r["speed"]) > 0.005 or abs(r["turn"]) > 0.005
            if r["mode"] == "LEAN" and moving_ask and lb.still_before(rows, i, 0.5) and \
                    not (abs(rows[i - 1]["speed"]) > 0.005 or abs(rows[i - 1]["turn"]) > 0.005):
                j = lb.window(rows, i, 1.5)
                # The ask each wheel would get: speed +- turn x 0.45 x 0.75 (turn authority at rest).
                def peak(fn):
                    return max(max(abs(fn(x["speed"]) + 0.3375 * x["turn"]), abs(fn(x["speed"]) - 0.3375 * x["turn"]))
                               for x in rows[i:j])
                p_as = peak(lambda s: s)
                p_12 = peak(reshape)
                went = any(max(abs(x["rpmL"]), abs(x["rpmR"])) > 20 for x in rows[i:j])
                back = min(x["speed"] for x in rows[i:j]) < -0.005 and max(x["speed"] for x in rows[i:j]) <= 0.005
                (real if went else nowhere).append((p_as, p_12, back, f))
                i = j
            else:
                i += 1
    print("Standstill hold: movements from rest (peak wheel ask, fraction of full speed)")
    print("  real starts n=%d, asks that went nowhere n=%d" % (len(real), len(nowhere)))
    for th in (0.04, 0.06, 0.08, 0.10):
        for k, name in ((0, "as ridden"), (1, "rev exp 1.2")):
            blocked_real = sum(1 for x in real if x[k] < th)
            passed_noise = sum(1 for x in nowhere if x[k] >= th)
            print("  breakaway %.2f %-12s real starts blocked %2d/%d   non-starts let through %2d/%d"
                  % (th, name, blocked_real, len(real), passed_noise, len(nowhere)))
    backs = [x for x in nowhere if x[2]]
    print("  non-starts that were back-only leans: %d; their peak ask median as ridden %.3f, with exp 1.2 %.3f"
          % (len(backs), med([x[0] for x in backs]), med([x[1] for x in backs])))


def smoother_steps():
    print("\nForward smoother: step ask from rest, seconds to |sent| >= 5.2 RPM and >= 16 RPM")
    for name, kw in (("0.15 / kd 0.5 (ridden)", dict(lowTau=0.15, kd=0.5)),
                     ("0.10 / kd 0.5", dict(lowTau=0.10, kd=0.5)),
                     ("0.08 / kd 0.5", dict(lowTau=0.08, kd=0.5)),
                     ("0.08 / kd 2.0 (code default kd)", dict(lowTau=0.08, kd=2.0))):
        out = []
        for ask in (10, 20, 35):
            s = Smoother(**kw)
            t5 = t16 = None
            for n in range(1, 400):
                v = s.step(-ask, 0.005)
                if t5 is None and v <= -5.2:
                    t5 = n * 0.005
                if t16 is None and v <= -16:
                    t16 = n * 0.005
            out.append("ask %2d: %s / %s" % (ask, "%.3f" % t5 if t5 else "  -  ", "%.3f" % t16 if t16 else "  -  "))
        print("  %-32s %s" % (name, "   ".join(out)))


def side_forward(files=(18, 19, 22, 24), tau=0.15, start=0.6, full=0.9):
    jumps_before = jumps_after = rows_n = 0
    for f in files:
        rows = load(f)
        state = None
        prev_raw = prev_f = None
        for a, b in zip(rows, rows[1:]):
            if b["mode"] != "LEAN":
                state = None
                continue
            over = (abs(b["turn"]) - start) / (full - start)
            w = max(0.0, min(1.0, over))
            dt = b["t"] - a["t"]
            if state is None or w <= 0:
                state = b["speed"]
            else:
                state += dt / (w * tau + dt) * (b["speed"] - state)
            if abs(b["turn"]) >= start and abs(a["turn"]) >= start:
                rows_n += 1
                if abs(b["speed"] - a["speed"]) > 0.1:
                    jumps_before += 1
                if prev_f is not None and abs(state - prev_f) > 0.1:
                    jumps_after += 1
            prev_f = state
    mins = rows_n / 48.0 / 60.0
    print("\nFixes 4: forward-command jumps > 0.1 per row with |turn| >= 0.6: %d before, %d after (%.1f min of far side lean; %.0f vs %.0f a minute)"
          % (jumps_before, jumps_after, mins, jumps_before / max(mins, 1e-6), jumps_after / max(mins, 1e-6)))


if __name__ == "__main__":
    standstill()
    smoother_steps()
    side_forward()
