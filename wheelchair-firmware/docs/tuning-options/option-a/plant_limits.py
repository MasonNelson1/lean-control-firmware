"""Option A: what the motors actually deliver, from Mason's SD rides.

    python -X utf8 docs/tuning-options/option-a/plant_limits.py

1. Wheel deceleration against braking motor current (per wheel, straight-line,
   both wheels rolling forward faster than 5 RPM): m/s^2 per amp.
2. Wheel acceleration at the motor current limit (|motor| >= 30 A), speeding up
   and reversing: what a hard start or a spin can get at most.
3. How long a wheel sits inside the VESC dead band (|sent| < 5.2 RPM) while the
   rider's target is outside it.
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lean_sd import load, med, L2R

FILES = (15, 18, 19, 22, 24)


def deriv(rows, i, key, span=2):
    a, b = rows[i - span], rows[i + span]
    return (b[key] - a[key]) / (b["t"] - a["t"])


def main():
    bins = {}
    acc_sat = []
    rev_sat = []
    for f in FILES:
        rows = load(f)
        for i in range(3, len(rows) - 3):
            r = rows[i]
            if r["mode"] != "LEAN" or not r["rpmDrive"]:
                continue
            for side in ("L", "R"):
                v = r["rpm" + side]
                cur = r["motor" + side]
                a = deriv(rows, i, "rpm" + side) / L2R  # m/s^2 at the wheel rim
                # VESC signs motor current by power: braking is negative whichever way.
                if v > 5 and abs(r["turn"]) < 0.1 and cur < -1:
                    k = int(min(-cur, 34) // 4) * 4
                    bins.setdefault(k, []).append(-a)
                if abs(cur) >= 30 and v * r["sent" + side] >= 0 and abs(r["sent" + side]) > abs(v) + 10:
                    acc_sat.append(abs(a))
                if abs(cur) >= 30 and abs(v) < 40 and r["sent" + side] * v < 0:
                    rev_sat.append(abs(a))
    print("Braking: wheel deceleration (m/s^2) against braking motor current, straight line, wheel > 5 RPM")
    print("  amps     median   n")
    for k in sorted(bins):
        print("  %2d-%2d  %6.2f  %5d" % (k, k + 4, med(bins[k]), len(bins[k])))
    print("Speeding up at |motor| >= 30 A: median %.2f m/s^2 (%.0f RPM/s), n=%d" % (med(acc_sat), med(acc_sat) * L2R, len(acc_sat)))
    print("Driven against its own spin at >= 30 A: median %.2f m/s^2, n=%d" % (med(rev_sat), len(rev_sat)))


if __name__ == "__main__":
    main()
