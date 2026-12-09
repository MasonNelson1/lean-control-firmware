"""Find the isolating moves (reps) in chair data and score each one.

A rep is one deliberate move that isolates one gain (docs/AUTO-TUNE-ROUTINE.md):

  turn    roll, then HOLD a side + forward lean on a circle (3 s or more), then sit up
  brake   roll at speed, lean back and HOLD until stopped
  launch  from a standstill, lean forward and HOLD (2.5 s or more)
  spin    a pivot on the spot (Option D's yaw gain)

The input is a lean_comp_fit.Track (50 ms grid, gaps as None), so live Bluetooth
lines and SD logs go through exactly the same code.

Each rep gets three numbers (score()):

  wobble    RMS of the steering command (speed for brake/launch, turn for turn/spin)
            in the 1-3 Hz band inside the hold: the 0.6 s rocking. x100 on the page.
  residual  signed, in the gain's own units: the gain in force minus the body's throw
            measured inside the hold (the slope of the raw CoP on the chair's
            acceleration 0.1-0.6 s earlier). Negative = under-compensated (raise it),
            positive = over-compensated (lower it). Only meaningful because the hold
            keeps the rider's intent constant; on free riding it is the wrong-signed
            fit of the 12/08 study.
  runaway   the chair doing more than the held lean asks: a turn still on after the
            rider sat up, a launch still speeding up on a flat lean, or the chair
            braking by itself while the rider is not leaning back.
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOOLS = os.path.dirname(HERE)
if TOOLS not in sys.path:
    sys.path.insert(0, TOOLS)
# Pit Wall runs from an untracked copy in the main checkout, whose tools/ lacks
# options-branch modules such as sd_decode.py (read lazily by lean_comp_fit for
# SD logs). Fall back to the options worktree's tools/ for anything missing here.
_WORK_TOOLS = os.path.join(os.environ.get("PITWALL_WORK") or
                           "C:/Users/CharlesFriley/Projects/LEAN-tuning/wheelchair-firmware", "tools")
if os.path.isdir(_WORK_TOOLS) and _WORK_TOOLS not in sys.path:
    sys.path.append(_WORK_TOOLS)
import lean_comp_fit as L  # noqa: E402

STEP_S = L.STEP_MS / 1000.0
TRIM_S = 0.5              # trimmed off the start of a hold: the lean is still arriving
BAND_FAST, BAND_SLOW = 3, 21   # moving averages (steps) whose difference is the 1-3 Hz band

KINDS = ("turn", "brake", "launch", "spin")


def steps(seconds):
    return int(round(seconds / STEP_S))


# ---------------------------------------------------------------- series helpers
def moving_average(col, width, min_frac=0.7):
    """Centred moving average over `width` steps; None where under min_frac of the
    window has data (the radio drops lines)."""
    n, half = len(col), width // 2
    out = [None] * n
    s = c = 0
    vals = [v if v is not None else 0.0 for v in col]
    have = [1 if v is not None else 0 for v in col]
    # running sums over [i-half, i+half]
    lo, hi = 0, -1
    for i in range(n):
        while hi < min(n - 1, i + half):
            hi += 1
            s += vals[hi]
            c += have[hi]
        while lo < i - half:
            s -= vals[lo]
            c -= have[lo]
            lo += 1
        if c >= min_frac * width and c > 0:
            out[i] = s / c
    return out


def band(col):
    """The 1-3 Hz part of a series: a 150 ms average minus a 1 s average."""
    fast, slow = moving_average(col, BAND_FAST), moving_average(col, BAND_SLOW)
    return [None if f is None or s is None else f - s for f, s in zip(fast, slow)]


def rms(values):
    v = [x for x in values if x is not None]
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else None


def median(values):
    v = sorted(x for x in values if x is not None)
    if not v:
        return None
    m = len(v) // 2
    return v[m] if len(v) % 2 else 0.5 * (v[m - 1] + v[m])


def mean(values):
    v = [x for x in values if x is not None]
    return sum(v) / len(v) if v else None


FILL_STEPS = 4   # gaps up to 200 ms are bridged (Bluetooth loses ~30% of lines, often 2-3 in a row)


def fill(col, max_gap=FILL_STEPS):
    """Linear interpolation across gaps of up to max_gap missing steps."""
    out = list(col)
    last = None
    for i, v in enumerate(col):
        if v is None:
            continue
        if last is not None and 1 < i - last <= max_gap + 1:
            a, b = col[last], v
            for k in range(last + 1, i):
                out[k] = a + (b - a) * (k - last) / (i - last)
        last = i
    return out


def prep(t):
    """Bridge the radio's short gaps in every series the reps use (once per track)."""
    if getattr(t, "_prepped", False):
        return t
    for name in ("x", "y", "v", "yaw", "speed", "turn"):
        setattr(t, name, fill(getattr(t, name)))
    # The acceleration again from the bridged wheel speed, with the firmware's 90 ms
    # low-pass, keeping the firmware's own value (DBG BLC) wherever it was logged:
    # lean_comp_fit differentiates before bridging, so every gap there doubles.
    k = STEP_S / (L.FILTER_TAU_S + STEP_S)
    a, f = [None] * t.n, None
    for i in range(t.n):
        if t.a_fw[i] is not None:
            f = t.a_fw[i]
        elif i and t.v[i] is not None and t.v[i - 1] is not None:
            d = max(-10.0, min(10.0, (t.v[i] - t.v[i - 1]) / STEP_S))
            f = d if f is None else f + k * (d - f)
        else:
            f = None
        a[i] = f
    t.a = a
    t.alat = [None if v is None or w is None else v * w for v, w in zip(t.v, t.yaw)]
    mode, last, gap = list(t.mode), None, 0
    for i, m in enumerate(mode):
        if m is None:
            gap += 1
            if last is not None and gap <= 10:
                mode[i] = last
        else:
            last, gap = m, 0
    t.mode = mode
    t._prepped = True
    return t


def runs(flags, max_gap):
    """[(start, end_inclusive)] of True runs, bridging gaps of up to max_gap steps."""
    out, start, last = [], None, None
    for i, f in enumerate(flags):
        if f:
            if start is None:
                start = i
            elif i - last - 1 > max_gap:
                out.append((start, last))
                start = i
            last = i
    if start is not None:
        out.append((start, last))
    return out


# ---------------------------------------------------------------- the reps
class Rep(dict):
    """A dict with: kind, start, end (the whole move), hold (a, b) inclusive, post_end,
    direction (+1/-1), ms (firmware ms of the hold start), clock, speed (m/s mean in
    the hold), boot, and the runaway check's own fields."""

    @property
    def hold_s(self):
        a, b = self["hold"]
        return (b - a + 1) * STEP_S


def _lean_ok(t, i):
    return t.mode[i] == "LEAN"


def find_turns(t, min_hold_s=3.0, min_speed=0.3, min_turn=0.2):
    s = moving_average(t.turn, 21)
    flags = [_lean_ok(t, i) and t.v[i] is not None and t.v[i] >= min_speed and s[i] is not None and abs(s[i]) >= min_turn
             for i in range(t.n)]
    reps = []
    for a, b in runs(flags, steps(0.5)):
        # one direction per rep: split where the averaged turn changes sign
        direction = 1 if (mean(s[a:b + 1]) or 0) > 0 else -1
        same = [i for i in range(a, b + 1) if s[i] is not None and s[i] * direction > 0]
        if not same:
            continue
        a, b = same[0], same[-1]
        hold_a, hold_b = a + steps(TRIM_S + 0.25), b - steps(0.25)
        if (hold_b - hold_a + 1) * STEP_S < min_hold_s - TRIM_S - 0.5:
            continue
        rep = Rep(kind="turn", start=a, end=b, hold=(hold_a, hold_b), post_end=min(t.n - 1, b + steps(1.0)),
                  direction=direction)
        _turn_runaway(t, rep)
        reps.append(rep)
    return [_finish(t, r) for r in reps]


def neutral_x(t):
    """The rider's sideways neutral on this track: the median raw CoP x while in LEAN
    with the turn command at about zero (cached on the track)."""
    if getattr(t, "_neutral_x", None) is None:
        xs = [t.x[i] for i in range(t.n) if t.mode[i] == "LEAN" and t.x[i] is not None and t.turn[i] is not None
              and abs(t.turn[i]) < 0.05]
        t._neutral_x = median(xs) if len(xs) > 20 else median([v for v in t.x if v is not None])
    return t._neutral_x


def _turn_runaway(t, rep):
    """Over-compensation holds a turn by itself: the rider's lean (raw CoP x, averaged
    over 0.5 s so the 0.6 s rocking does not count) is back near neutral for 0.5 s,
    but the turn command is still more than half of what the hold asked 0.5 s later.
    When found, the hold ends where the rider sat up."""
    neutral = neutral_x(t)
    xs = moving_average(t.x, 11)
    h0 = rep["hold"][0]
    h1 = min(rep["hold"][1], h0 + steps(2.0))
    held = median(xs[h0:h1 + 1])
    turn_held = mean([abs(v) for v in t.turn[h0:h1 + 1] if v is not None])
    rep["runaway"], rep["runaway_why"] = False, ""
    if neutral is None or held is None or turn_held is None or abs(held - neutral) < 0.3:
        rep["runaway_checked"] = False
        return
    rep["runaway_checked"] = True
    near = lambda i: xs[i] is not None and abs(xs[i] - neutral) < 0.35 * abs(held - neutral)  # noqa: E731
    first = None
    for i in range(h0 + steps(1.0), rep["post_end"] - steps(0.5) + 1):
        if all(near(k) for k in range(i, i + steps(0.5))):
            first = i
            break
    if first is None:
        return
    if first < rep["hold"][1]:
        rep["hold"] = (h0, max(h0 + steps(1.0), first - 1))
    turn_after = [abs(t.turn[i]) for i in range(first + steps(0.5), min(first + steps(1.0), t.n - 1) + 1)
                  if t.turn[i] is not None]
    if turn_after and mean(turn_after) > 0.5 * turn_held:
        rep["runaway"] = True
        rep["runaway_why"] = (f"the turn was still on ({mean(turn_after):.2f} of full) 0.5 s after you sat up "
                              f"(held {turn_held:.2f})")


def find_brakes(t, min_speed=0.8, stop_speed=0.15, max_s=6.0):
    reps = []
    i = 1
    while i < t.n:
        if not (t.v[i] is not None and t.v[i] < stop_speed and t.v[i - 1] is not None and t.v[i - 1] >= stop_speed
                and _lean_ok(t, i)):
            i += 1
            continue
        stop = i
        # back to where the slowing began
        k = stop
        while k > 0 and stop - k < steps(max_s) and (t.a[k - 1] is None or t.a[k - 1] < -0.15 or
                                                     (t.v[k - 1] is not None and t.v[k - 1] < 0.5)):
            k -= 1
        start = k
        vmax = max([v for v in t.v[start:stop] if v is not None] or [0.0])
        if vmax < min_speed or (stop - start + 1) * STEP_S < 0.6:
            i += 1
            continue
        cmds = [c for c in t.speed[start:stop + 1] if c is not None]
        back = sum(1 for c in cmds if c < 0.1)
        if not cmds or back < 0.7 * len(cmds) or not all(_lean_ok(t, j) or t.mode[j] is None for j in range(start, stop + 1)):
            i += 1
            continue
        # The hold runs a little past the stop: the rider still leans back, and the body
        # swings back as the deceleration ends, which is part of the throw to measure.
        rep = Rep(kind="brake", start=start, end=stop, hold=(min(stop, start + steps(0.2)),
                                                             min(t.n - 1, stop + steps(0.5))),
                  post_end=min(t.n - 1, stop + steps(1.0)), direction=1, from_speed=vmax)
        _brake_rebound(t, rep)
        sb = self_brakes(t, max(0, start - steps(8.0)), max(0, start - steps(0.5)))
        rep["runaway"] = bool(sb)
        rep["runaway_checked"] = True
        rep["runaway_why"] = (f"the chair braked by itself {len(sb)} time(s) on the roll-in while you were not "
                              "leaning back") if sb else ""
        reps.append(rep)
        i = stop + steps(1.0)
    return [_finish(t, r) for r in reps]


def _brake_rebound(t, rep):
    """The 12/01 rebound: the speed command drops, then climbs back while the rider
    still leans back. The biggest climb from the running minimum while rolling."""
    lo, best = None, 0.0
    a, b = rep["hold"]
    for i in range(a, b + 1):
        c = t.speed[i]
        if c is None or t.v[i] is None or t.v[i] < 0.3:
            continue
        lo = c if lo is None else min(lo, c)
        best = max(best, c - lo)
    rep["rebound"] = best


def self_brakes(t, a, b, decel=0.8):
    """Steps (one per event) in [a, b] where the chair slowed harder than `decel` m/s^2
    for 0.3 s while rolling forward in LEAN, the rider's raw y (lean) had not gone
    back by more than 0.15 in over the last second, and the speed command fell: the
    over-compensated chair braking itself."""
    out, i = [], max(a, steps(1.0))
    while i <= b:
        if (_lean_ok(t, i) and t.v[i] is not None and t.v[i] > 0.6 and t.a[i] is not None and t.a[i] < -decel):
            span = range(i, min(i + steps(0.3), t.n))
            if all(t.a[k] is not None and t.a[k] < -decel for k in span):
                y_now, y_before = t.y[i], t.y[i - steps(1.0)]
                c_now, c_before = t.speed[i], t.speed[i - steps(1.0)]
                if (y_now is not None and y_before is not None and y_now > y_before - 0.15 and
                        c_now is not None and c_before is not None and c_now < c_before - 0.1 and c_before > 0.1):
                    out.append(i)
                    i += steps(2.0)
                    continue
        i += 1
    return out


def find_launches(t, min_hold_s=2.5, still_speed=0.1, min_cmd=0.15):
    reps = []
    s = moving_average(t.speed, 11)
    i = steps(0.5)
    while i < t.n:
        # a standstill of 0.5 s, then the command rises
        still = all(t.v[k] is not None and abs(t.v[k]) < still_speed for k in range(i - steps(0.5), i))
        if not (still and _lean_ok(t, i) and t.speed[i] is not None and t.speed[i] > 0.1):
            i += 1
            continue
        onset = i
        k = onset
        while k + 1 < t.n and (s[k + 1] is None or s[k + 1] >= min_cmd) and _lean_ok(t, k + 1) \
                and (t.v[k + 1] is None or t.v[k + 1] >= -0.1):
            k += 1
        end = k
        if (end - onset + 1) * STEP_S < min_hold_s:
            i = end + 1
            continue
        rep = Rep(kind="launch", start=onset, end=end, hold=(onset + steps(TRIM_S), end),
                  post_end=min(t.n - 1, end + steps(1.0)), direction=1)
        _launch_runaway(t, rep)
        reps.append(rep)
        i = end + steps(1.0)
    return [_finish(t, r) for r in reps]


def _launch_runaway(t, rep):
    """Over-compensation keeps a launch speeding up on a flat lean: over the last 1.5 s
    of the hold the chair still accelerates (> 0.4 m/s^2 on average) while the raw y
    (lean) is flat or falling, and it ends 0.6 m/s or more above where it was 1.5 s in."""
    a, b = rep["start"], rep["end"]
    rep["runaway"], rep["runaway_why"], rep["runaway_checked"] = False, "", False
    if (b - a) < steps(3.0):
        return
    tail = range(b - steps(1.5), b + 1)
    acc = mean([t.a[k] for k in tail])
    y0, y1 = mean(t.y[b - steps(1.5):b - steps(1.0)]), mean(t.y[b - steps(0.5):b + 1])
    v_early, v_end = mean(t.v[a + steps(1.3):a + steps(1.7)]), mean(t.v[b - steps(0.3):b + 1])
    if None in (acc, y0, y1, v_early, v_end):
        return
    rep["runaway_checked"] = True
    if acc > 0.4 and y1 <= y0 + 0.1 and v_end >= v_early + 0.6:
        rep["runaway"] = True
        rep["runaway_why"] = (f"still speeding up ({acc:.1f} m/s² at {v_end:.1f} m/s) with your lean flat: the chair "
                              "is feeding itself")


def find_spins(t, max_speed=0.35, min_yaw=0.8, min_s=0.4, max_s=5.0):
    flags = [_lean_ok(t, i) and t.v[i] is not None and abs(t.v[i]) < max_speed and t.yaw[i] is not None
             and abs(t.yaw[i]) > min_yaw for i in range(t.n)]
    reps = []
    for a, b in runs(flags, 1):
        dur = (b - a + 1) * STEP_S
        if not min_s <= dur <= max_s:
            continue
        direction = 1 if (mean(t.yaw[a:b + 1]) or 0) > 0 else -1
        post = min(t.n - 1, b + steps(0.5))
        rep = Rep(kind="spin", start=a, end=b, hold=(a, post), post_end=min(t.n - 1, b + steps(1.0)),
                  direction=direction, runaway=False, runaway_why="", runaway_checked=False)
        # a spin that keeps itself going: still turning 0.5 s after the side lean is gone
        reps.append(rep)
    return [_finish(t, r) for r in reps]


def _finish(t, rep):
    a, b = rep["hold"]
    rep["ms"] = t.t0 + L.STEP_MS * rep["start"]
    rep["ms_end"] = t.t0 + L.STEP_MS * rep["post_end"]
    rep["hold_ms"] = (t.t0 + L.STEP_MS * a, t.t0 + L.STEP_MS * b)
    rep["clock"] = next((t.clock[k] for k in range(rep["start"], rep["end"] + 1) if t.clock[k] is not None), None)
    rep["speed"] = mean(t.v[a:b + 1])
    rep.setdefault("runaway", False)
    rep.setdefault("runaway_why", "")
    rep.setdefault("runaway_checked", False)
    return rep


FINDERS = {"turn": find_turns, "brake": find_brakes, "launch": find_launches, "spin": find_spins}


def find(t, kind):
    return FINDERS[kind](prep(t))


# ---------------------------------------------------------------- scoring
def _regressor(t, axis):
    """The chair's acceleration that throws the body along the CoP axis the gain acts
    on, and the sign that turns the CoP's slope on it into the body's gain."""
    if axis == "lat":
        return t.x, t.alat, 1.0
    if axis == "brake":
        return t.y, [None if a is None else max(-a, 0.0) for a in t.a], 1.0
    if axis == "launch":
        return t.y, [None if a is None else max(a, 0.0) for a in t.a], -1.0
    if axis == "yaw":
        return t.x, t.yaw, 1.0
    raise ValueError(axis)


DL_LAGS = (2, 4, 6, 8, 10, 12)   # steps: the acceleration 0.1-0.6 s before the CoP sample
MIN_POINTS = 12


def body_gain(t, rep, axis):
    """The body's throw inside the hold, in the gain's units. Both the raw CoP and the
    chair's acceleration are cut to the 1-3 Hz band first (slow drift is the rider
    changing the lean; above 3 Hz is sensor noise), then the CoP is fitted on the
    acceleration 0.1-0.6 s earlier (distributed lags), and the throw is the sum of
    the lag coefficients. Without the band filter, free riding reads wrong-signed:
    a rider leaning further into a turn makes the turn harder, which a plain fit
    reads as a negative throw (checked on 12/05).
    Returns (gain, standard error, points, spread of the acceleration), Nones when the
    hold has too little data or the acceleration hardly moved."""
    cop, reg, sign = _regressor(t, axis)
    cop, reg = band(cop), band(reg)
    a, b = rep["hold"]
    k = len(DL_LAGS) + 1
    nm = L.Normal(k)
    pts = []
    for i in range(a, b + 1):
        row = [reg[i - lag] if i - lag >= 0 else None for lag in DL_LAGS]
        if cop[i] is None or any(r is None for r in row):
            continue
        nm.add(row + [1.0], cop[i])
        pts.append((row, cop[i]))
    n = len(pts)
    if n < max(MIN_POINTS, k + 6):
        return None, None, n, None
    first = [p[0][0] for p in pts]
    m0 = sum(first) / n
    spread = math.sqrt(sum((v - m0) ** 2 for v in first) / n)
    if spread < 0.02:   # the acceleration hardly rocked: nothing to fit (a smooth rep)
        return None, None, n, spread
    A = nm.full()
    c = L.solve(A, nm.xy, 1e-6)
    if not c:
        return None, None, n, spread
    gain = sum(c[:-1])
    resid = sum((y - sum(ci * ri for ci, ri in zip(c, row + [1.0]))) ** 2 for row, y in pts) / max(1, n - k)
    z = L.solve(A, [1.0] * (k - 1) + [0.0], 1e-6)
    var = resid * sum(z[:-1]) if z else None
    # Neighbouring 50 ms samples are far from independent (a 0.6 s sway): count one in 4.
    se = 2.0 * math.sqrt(var) if var and var > 0 else None
    return sign * gain, se, n, spread


def score(t, rep, g, in_force, sway=None):
    """Score one rep for gain spec g (gains.GAINS entry) with `in_force` the value the
    chair had during it. sway: the rider's CoP sway sitting still (in), if measured,
    which sets a floor on the noise. Returns a dict for the page and the search."""
    prep(t)
    a, b = rep["hold"]
    sig = t.speed if g["signal"] == "speed" else t.turn
    if rep["kind"] == "brake" and g["signal"] == "speed":
        # A stop is too short for a 1-3 Hz band: its wobble is the rebound (the command
        # climbing back while the rider still leans back), the 12/01 symptom.
        wob = rep.get("rebound")
    else:
        wob = rms(band(sig)[a:b + 1])
    out = dict(kind=rep["kind"], ms=rep["ms"], ms_end=rep["ms_end"], clock=rep.get("clock"),
               hold_s=round(rep.hold_s, 2), speed=rep.get("speed"), direction=rep.get("direction"),
               value=in_force, wobble=wob, runaway=bool(rep.get("runaway")), runaway_why=rep.get("runaway_why", ""),
               runaway_checked=bool(rep.get("runaway_checked")), rebound=rep.get("rebound"),
               from_speed=rep.get("from_speed"), residual=None, body=None, se=None, floor=None)
    if g.get("residual") and in_force is not None:
        body, se, n, spread = body_gain(t, rep, g["residual"])
        out["n"] = n
        if body is None and spread is not None and spread < 0.02:
            # The acceleration hardly moved: a smooth rep. Inside the noise by definition.
            out.update(residual=0.0, se=None, floor=0.02, quiet=True)
        elif body is None:
            # Too little data in the hold (a short rep, or the radio lost it): no reading.
            out.update(residual=None, quiet=False, why_none="too little data in the hold to read the throw")
        else:
            if sway and spread:
                se = max(se, 2.0 * sway / (spread * math.sqrt(max(1, n) / 4.0)))
            out.update(body=body, se=se, residual=in_force - body, floor=max(0.02, 2.0 * se), quiet=False)
    return out


def quality(score_):
    """One number for the chart and the 'worse/better' rule: the wobble, with a
    runaway counted as off the chart."""
    if score_.get("runaway"):
        return float("inf")
    return score_.get("wobble") if score_.get("wobble") is not None else float("nan")


def tracks_from_lines(lines):
    """Tap-format lines (header first) -> Tracks, one per power-on."""
    return [prep(t) for t in L.tracks(L.read_tap(lines))]


def tracks_from_file(path, start=None, end=None):
    return [prep(t) for t in L.tracks(L.load(path), start, end)]


def live_hold(t, kind):
    """Seconds the rider has been holding the move at the end of the data, or 0, for
    the coach line ('holding 3.2 s')."""
    if t is None or t.n < 5:
        return 0.0
    i = t.n - 1
    while i > 0 and t.mode[i] is None:
        i -= 1
    if kind in ("turn", "spin"):
        s = moving_average(t.turn[-steps(12):], 7)
        k = len(s) - 1
        while k >= 0 and (s[k] is None or abs(s[k]) >= 0.2):
            k -= 1
        return (len(s) - 1 - k) * STEP_S if s and s[-1] is not None and abs(s[-1]) >= 0.2 else 0.0
    if kind == "launch":
        s = t.speed[-steps(12):]
        k = len(s) - 1
        while k >= 0 and (s[k] is None or s[k] >= 0.15):
            k -= 1
        return (len(s) - 1 - k) * STEP_S if s and s[-1] is not None and s[-1] >= 0.15 else 0.0
    if kind == "brake":
        s = t.speed[-steps(8):]
        k = len(s) - 1
        while k >= 0 and (s[k] is None or s[k] < 0.1):
            k -= 1
        moving = t.v[i] is not None and t.v[i] > 0.15
        return (len(s) - 1 - k) * STEP_S if moving and s and s[-1] is not None and s[-1] < 0.1 else 0.0
    return 0.0
