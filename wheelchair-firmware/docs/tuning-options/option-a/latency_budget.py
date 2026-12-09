"""Option A latency budget: split each manoeuvre in Mason's SD rides into stages.

    python -X utf8 docs/tuning-options/option-a/latency_budget.py [--files 15,18,19,22,24] [--events]

Times are seconds from t0: the rider's lean crossing the dead zone (starts,
spins), or the forward lean being let go (stops, reversals). Thresholds are in
the detectors below. Plain Python; reads the decoded CSVs (tools/sd_decode.py)
from LEAN_SD (lean_sd.py).
"""
import argparse, math, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lean_sd import load, med, L2R, DEG_PER_RPM_HALF

# A spin "on the spot" starts with both wheels under SPIN_REST_RPM for 0.3 s and lasts
# while the middle of the chair stays under SPIN_SPOT_RPM (0.63 m/s; Mason often creeps).
SPIN_REST_RPM = 8.0
SPIN_SPOT_RPM = 20.0
VESC_DB = 5.2          # wheel RPM under which the VESC speed loop shorts the motor (min ERPM 300)


def m(r, a, b):
    return 0.5 * (r[a] + r[b])


def half(r, a, b):
    return 0.5 * (r[a] - r[b])


def tfind(rows, i0, i1, cond):
    for i in range(i0, min(i1, len(rows))):
        if cond(rows[i]):
            return rows[i]["t"] - rows[i0]["t"]
    return None


def armed(rows, i):
    return rows[i]["mode"] == "LEAN" and rows[i]["rpmDrive"] == 1


def still_before(rows, i, secs, lim=2.0):
    t = rows[i]["t"]
    j = i - 1
    while j >= 0 and t - rows[j]["t"] < secs:
        r = rows[j]
        if not armed(rows, j) or abs(r["rpmL"]) > lim or abs(r["rpmR"]) > lim:
            return False
        j -= 1
    return j >= 0


def window(rows, i, secs):
    j = i
    while j < len(rows) and rows[j]["t"] - rows[i]["t"] < secs and armed(rows, j):
        j += 1
    return j


def frac_time(rows, i0, i1, cond):
    n = 0.0
    for i in range(i0, min(i1, len(rows)) - 1):
        if cond(rows[i]):
            n += rows[i + 1]["t"] - rows[i]["t"]
    return n


def yaw_track(rows, i0, i1):
    """Integrated heading (deg) from the wheel speeds, and the peak yaw rate and when."""
    yaw = 0.0
    out = []
    peak = (0.0, None)
    for i in range(i0, i1 - 1):
        r = rows[i]
        dt = rows[i + 1]["t"] - r["t"]
        rate = half(r, "rpmL", "rpmR") * DEG_PER_RPM_HALF
        yaw += rate * dt
        out.append((rows[i + 1]["t"] - rows[i0]["t"], yaw, rate))
        if abs(rate) > abs(peak[0]):
            peak = (rate, r["t"] - rows[i0]["t"])
    return out, peak


def dist(rows, i0, i1):
    d = 0.0
    for i in range(i0, i1 - 1):
        d += m(rows[i], "rpmL", "rpmR") / L2R * (rows[i + 1]["t"] - rows[i]["t"])
    return d


# ---------------------------------------------------------------- detectors
def starts(rows, f, sign):
    """From rest (both wheels under 2 RPM for 0.5 s), the speed command leaves zero."""
    ev = []
    i = 1
    while i < len(rows):
        r = rows[i]
        if armed(rows, i) and sign * r["speed"] > 0.005 and sign * rows[i - 1]["speed"] <= 0.005 and \
                still_before(rows, i, 0.5) and abs(r["turn"]) < 0.15:
            j = window(rows, i, 4.0)
            seg = rows[i:j]
            if not seg or max(abs(x["turn"]) for x in seg[:50]) > 0.4:
                i += 1
                continue
            e = dict(file=f, t=r["t"])
            e["cmd10"] = tfind(rows, i, j, lambda x: sign * x["speed"] >= 0.10)
            e["peakcmd"] = max(sign * x["speed"] for x in seg[:100])
            e["held"] = tfind(rows, i, j, lambda x: sign * m(x, "targetL", "targetR") > 0.5)
            e["tgt8"] = tfind(rows, i, j, lambda x: sign * m(x, "targetL", "targetR") >= 8)
            e["sentdb"] = tfind(rows, i, j, lambda x: sign * m(x, "sentL", "sentR") >= VESC_DB)
            e["rpm3"] = tfind(rows, i, j, lambda x: sign * m(x, "rpmL", "rpmR") >= 3)
            e["rpm16"] = tfind(rows, i, j, lambda x: sign * m(x, "rpmL", "rpmR") >= 16)
            e["clean"] = e["peakcmd"] >= 0.04
            ev.append(e)
            i = j
        else:
            i += 1
    return ev


def reversals(rows, f):
    """Forward roll (>= 15 RPM), forward lean let go, a backward ask within 2.5 s."""
    ev = []
    i = 1
    while i < len(rows):
        r = rows[i]
        p = rows[i - 1]
        if armed(rows, i) and r["speed"] <= 0.0 and p["speed"] > 0.0 and m(r, "rpmL", "rpmR") >= 15:
            j = window(rows, i, 4.0)
            k = None
            for q in range(i, min(j, i + 120)):
                if rows[q]["speed"] < -0.005:
                    k = q
                    break
                if rows[q]["speed"] > 0.08:
                    break
            if k is None or max(abs(x["turn"]) for x in rows[i:j][:80]) > 0.5:
                i += 1
                continue
            e = dict(file=f, t=r["t"], v0=m(r, "rpmL", "rpmR") / L2R)
            e["rawback"] = tfind(rows, i, j, lambda x: x["copDy"] <= -0.25)
            e["askback"] = rows[k]["t"] - r["t"]
            e["askmeaning"] = tfind(rows, i, j, lambda x: x["speed"] <= -0.08)
            e["tgtneg"] = tfind(rows, i, j, lambda x: m(x, "targetL", "targetR") <= -5)
            e["sentneg"] = tfind(rows, i, j, lambda x: m(x, "sentL", "sentR") < 0)
            e["sentdb"] = tfind(rows, i, j, lambda x: m(x, "sentL", "sentR") <= -VESC_DB)
            e["rpm3"] = tfind(rows, i, j, lambda x: m(x, "rpmL", "rpmR") <= 3)
            e["rpmm3"] = tfind(rows, i, j, lambda x: m(x, "rpmL", "rpmR") <= -3)
            e["rpm16"] = tfind(rows, i, j, lambda x: m(x, "rpmL", "rpmR") <= -16)
            e["nearzero"] = (e["rpmm3"] - e["rpm3"]) if e["rpm3"] is not None and e["rpmm3"] is not None else None
            e["peakback"] = -min(m(x, "rpmL", "rpmR") for x in rows[i:j]) / L2R
            e["minspeed"] = min(x["speed"] for x in rows[i:j])
            # What holds the wheels near zero (from rpm <= 3 to rpm <= -3, or 1.5 s).
            if e["rpm3"] is not None:
                a = i + int(round(e["rpm3"] * 48))
                b = (a + 72) if e["rpmm3"] is None else i + int(round(e["rpmm3"] * 48))
                a = max(a, i)
                b = max(min(b, j), a + 1)
                e["nz_guard"] = frac_time(rows, a, b, lambda x: x["guardL"] or x["guardR"])
                e["nz_askzero"] = frac_time(rows, a, b, lambda x: m(x, "targetL", "targetR") > -VESC_DB
                                            and not (x["guardL"] or x["guardR"]))
                e["nz_sentdb"] = frac_time(rows, a, b, lambda x: abs(m(x, "sentL", "sentR")) < VESC_DB
                                           and m(x, "targetL", "targetR") <= -VESC_DB and not (x["guardL"] or x["guardR"]))
                e["nz_stuck"] = frac_time(rows, a, b, lambda x: m(x, "sentL", "sentR") <= -VESC_DB)
            ev.append(e)
            i = j
        else:
            i += 1
    return ev


def stops(rows, f):
    """From >= 30 RPM (0.95 m/s) the speed command drops to <= 0.02 and stays low to standstill."""
    ev = []
    i = 1
    while i < len(rows):
        r = rows[i]
        p = rows[i - 1]
        if armed(rows, i) and r["speed"] <= 0.02 and p["speed"] > 0.02 and m(r, "rpmL", "rpmR") >= 30:
            j = window(rows, i, 5.0)
            k = None
            for q in range(i, j):
                if rows[q]["speed"] > 0.05:
                    break
                if m(rows[q], "rpmL", "rpmR") <= 3:
                    k = q
                    break
            if k is None or max(abs(x["turn"]) for x in rows[i:k + 1]) > 0.4:
                i += 1
                continue
            v0 = m(r, "rpmL", "rpmR")
            e = dict(file=f, t=r["t"], v0=v0 / L2R)
            e["tgtdrop"] = tfind(rows, i, j, lambda x: m(x, "targetL", "targetR") <= 0.5 * v0)
            e["sentdrop"] = tfind(rows, i, j, lambda x: m(x, "sentL", "sentR") <= 0.8 * v0)
            e["brake5"] = tfind(rows, i, j, lambda x: min(x["motorL"], x["motorR"]) <= -5)
            e["rpm50"] = tfind(rows, i, j, lambda x: m(x, "rpmL", "rpmR") <= 0.5 * v0)
            e["still"] = rows[k]["t"] - r["t"]
            e["dec"] = (v0 / L2R) / e["still"]
            e["guardfrac"] = frac_time(rows, i, k + 1, lambda x: x["guardL"] or x["guardR"]) / max(e["still"], 1e-3)
            e["peakbrake"] = -min(min(x["motorL"], x["motorR"]) for x in rows[i:k + 1])
            a = next((q for q in range(i, k + 1) if m(rows[q], "rpmL", "rpmR") <= 15), k)
            e["tail"] = rows[k]["t"] - rows[a]["t"]
            e["tailbrake"] = med([-0.5 * (x["motorL"] + x["motorR"]) for x in rows[a:k + 1]])
            e["minspeed"] = min(x["speed"] for x in rows[i:k + 1])
            ev.append(e)
            i = k + 1
        else:
            i += 1
    return ev


def spins(rows, f, rolling):
    """On the spot: from rest, the turn command leaves zero, 180 deg within 4 s, mean
    wheel speed under 12 RPM. From a roll: rolling >= 20 RPM, turn rises past 0.3."""
    ev = []
    i = 1
    while i < len(rows):
        r = rows[i]
        p = rows[i - 1]
        if not armed(rows, i):
            i += 1
            continue
        if rolling:
            ok = abs(m(r, "rpmL", "rpmR")) >= 20 and abs(r["turn"]) >= 0.3 and abs(p["turn"]) < 0.3
        else:
            ok = abs(r["turn"]) > 0.005 and abs(p["turn"]) <= 0.005 and still_before(rows, i, 0.3, SPIN_REST_RPM)
        if not ok:
            i += 1
            continue
        j = window(rows, i, 4.0)
        if rolling:
            # Decisive flicks only: the turn command goes from 0.3 to 0.8 within 0.25 s.
            if tfind(rows, i, min(j, i + 13), lambda x: abs(x["turn"]) >= 0.8) is None:
                i += 1
                continue
        else:
            # On the spot ends when the chair's middle moves faster than 15 RPM (0.47 m/s):
            # Mason often drove off out of the spin.
            j = next((q for q in range(i, j) if abs(m(rows[q], "rpmL", "rpmR")) > SPIN_SPOT_RPM), j)
        track, peak = yaw_track(rows, i, j)
        need = 180 if rolling else 60
        k180 = next((n for n, (t, y, rt) in enumerate(track) if abs(y) >= need), None)
        if k180 is None:
            i += 1
            continue
        sgn = 1 if track[k180][1] > 0 else -1
        e = dict(file=f, t=r["t"], v0=m(r, "rpmL", "rpmR") / L2R)
        e["t45"] = next(t for t, y, rt in track if abs(y) >= 45)
        e["t90"] = next((t for t, y, rt in track if abs(y) >= 90), None)
        e["t180"] = next((t for t, y, rt in track if abs(y) >= 180), None)
        e["yaw"] = max(abs(y) for t, y, rt in track)
        e["peak"] = abs(peak[0])
        e["tpeak"] = peak[1]
        k180 = next((n for n, (t, y, rt) in enumerate(track) if abs(y) >= 180), len(track) - 1)
        e["t180"] = e["t180"] if e["t180"] is not None else None
        e["turn50"] = tfind(rows, i, j, lambda x: sgn * x["turn"] >= 0.5)
        e["held"] = tfind(rows, i, j, lambda x: max(abs(x["targetL"]), abs(x["targetR"])) > 0)
        e["tgt20"] = tfind(rows, i, j, lambda x: sgn * half(x, "targetL", "targetR") >= 20)
        e["sent20"] = tfind(rows, i, j, lambda x: sgn * half(x, "sentL", "sentR") >= 20)
        e["rpm10"] = tfind(rows, i, j, lambda x: sgn * half(x, "rpmL", "rpmR") >= 10)
        e["rpm20"] = tfind(rows, i, j, lambda x: sgn * half(x, "rpmL", "rpmR") >= 20)
        e["dist"] = dist(rows, i, i + k180 + 2)
        e["guardfrac"] = frac_time(rows, i, i + k180 + 1, lambda x: x["guardL"] or x["guardR"]) / max(track[k180][0], 1e-3)
        e["maxturn"] = max(sgn * x["turn"] for x in rows[i:i + k180 + 1])
        e["maxtgt"] = max(sgn * half(x, "targetL", "targetR") for x in rows[i:i + k180 + 1])
        e["maxsent"] = max(sgn * half(x, "sentL", "sentR") for x in rows[i:i + k180 + 1])
        ev.append(e)
        i = i + k180 + 1
    return ev


def fmt(v, w=6, p=2):
    if v is None:
        return " " * (w - 1) + "-"
    if isinstance(v, bool):
        return ("y" if v else "n").rjust(w)
    return ("%" + str(w) + "." + str(p) + "f") % v


def summarize(name, ev, keys):
    print("\n## %s: %d events" % (name, len(ev)))
    print("stage".ljust(12), "median", "  min ", "  max ", " n(reached)")
    for k in keys:
        xs = [e[k] for e in ev if e.get(k) is not None]
        if not xs:
            print(k.ljust(12), "  never")
            continue
        print(k.ljust(12), fmt(med(xs)), fmt(min(xs)), fmt(max(xs)), " %d/%d" % (len(xs), len(ev)))


KEYS = {
    "start": ["cmd10", "held", "tgt8", "sentdb", "rpm3", "rpm16", "peakcmd"],
    "backrest": ["cmd10", "held", "tgt8", "sentdb", "rpm3", "rpm16", "peakcmd"],
    "reverse": ["v0", "rawback", "askback", "askmeaning", "tgtneg", "rpm3", "sentneg", "sentdb", "rpmm3", "rpm16",
                "nearzero", "nz_guard", "nz_askzero", "nz_sentdb", "nz_stuck", "peakback", "minspeed"],
    "stop": ["v0", "tgtdrop", "sentdrop", "brake5", "rpm50", "tail", "tailbrake", "still", "dec", "guardfrac",
             "peakbrake", "minspeed"],
    "spin": ["held", "turn50", "tgt20", "sent20", "rpm10", "rpm20", "t45", "t90", "tpeak", "t180", "peak", "yaw",
             "dist", "maxturn", "maxtgt", "maxsent", "guardfrac"],
    "rollspin": ["v0", "turn50", "tgt20", "sent20", "rpm10", "rpm20", "t45", "t90", "tpeak", "t180", "peak", "dist",
                 "maxturn", "maxtgt", "maxsent", "guardfrac"],
}


def collect(files):
    S = {k: [] for k in KEYS}
    for f in files:
        rows = load(f)
        S["start"] += starts(rows, f, +1)
        S["backrest"] += starts(rows, f, -1)
        S["reverse"] += reversals(rows, f)
        S["stop"] += stops(rows, f)
        S["spin"] += spins(rows, f, False)
        S["rollspin"] += spins(rows, f, True)
    S["start"] = [e for e in S["start"] if e["clean"]]
    S["backrest"] = [e for e in S["backrest"] if e["clean"]]
    return S


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--files", default="15,18,19,22,24")
    ap.add_argument("--events", action="store_true")
    a = ap.parse_args()
    S = collect([int(x) for x in a.files.split(",")])
    for name, ev in S.items():
        summarize(name, ev, KEYS[name])
        if a.events:
            for e in ev:
                print("   ", "%2d %7.2f" % (e["file"], e["t"]), " ".join("%s=%s" % (k, fmt(e.get(k), 1)) for k in KEYS[name]))


if __name__ == "__main__":
    main()
