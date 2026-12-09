r"""Fit a rider's lean compensation gains from a ride log (study tool, 2026-12-08).

    python -X utf8 tools\lean_comp_fit.py LOG                          # the whole log
    python -X utf8 tools\lean_comp_fit.py LOG --from 13:37 --to 16:20  # one stretch (the log's clock)
    python -X utf8 tools\lean_comp_fit.py LOG --riders                 # who sat when: calibrations, plate load
    python -X utf8 tools\lean_comp_fit.py LOG --current 0.2,0.2,0.235  # also propose a limited step from these
    python -X utf8 tools\lean_comp_fit.py logs\sd\LEAN0007.BIN         # an SD card log (50 Hz, nothing dropped)
    python -X utf8 tools\lean_comp_fit.py --simulate                   # the estimators on a simulated rider

Reads logs only; never talks to the chair. For each compensation (braking 97,
launch 123, turn 125) it prints the gain, in the setting's own units (inches of
CoP per m/s^2), that explains the CoP movement the chair's own acceleration
caused. docs/AUTO-LEAN-COMP.md has the physics, the method, the results on the
12/05 and 12/08 logs, and what is and is not trustworthy. Short version:

The CoP the chair measures is intent + false lean:

    y = y_intent + Cb * decel      braking throws the body forward (y up)
    y = y_intent - Cl * accel      a launch leaves it behind (y down)
    x = x_intent + Ct * alat       a left turn (alat > 0) throws it right (x up)

and the gain that cancels the false lean is C. In LEAN the intent CAUSES the
acceleration, so a plain regression mixes the two. Estimators, best first:

  still   The rider sat still on purpose while the chair drove itself (REMOTE): the
          intent is constant and a steady-state regression is unbiased. Recovers
          simulated gains within a few percent from 2-3 minutes. No such ride exists yet.
  dither  The firmware added small random pulses of its own (proposed 'DBG DITHER'
          line): an instrumental-variable fit the loop cannot bias. Simulation only, not
          in the firmware. Turn: within ~20% from 10 minutes. Forward: useless at
          +-0.25 m/s pulses (the rider's own leaning swamps them).
  arx     Ordinary LEAN riding, closed-loop prediction-error fit. In simulation the
          TURN gain comes out at 60-100% of the truth and tells a 0.3 body from a 1.2
          body on every seed; braking and launch do not (a 0.15 and a 0.6 body overlap).
          So from ordinary riding: turn, for ranking riders; brake and launch, no.
  naive   y on a. Biased by the loop, wrong-signed on every real ride: printed so the
          bias is visible.
  events  Onsets of hard brakes and launches with a line per event. Also wrong-signed
          on the 20 Hz logs (riders are still ramping their lean through the window).
"""

import argparse
import os
import random
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

# Chair constants (src/brake_lean_comp.h, src/config/DriveSettings.cpp).
WHEEL_CIRCUMFERENCE_M = 1.899  # 24 in wheels, 74.75 in
TRACK_M = 0.94                  # measured 2026-12-05
FADE_START_MS, FADE_FULL_MS = 0.2, 0.5
FILTER_TAU_S = 0.09
STEP_MS = 50                    # tap telemetry row spacing (20 Hz)
MPS_PER_RPM = WHEEL_CIRCUMFERENCE_M / 60.0
MAX_BELIEVED = 4.0              # m/s^2, brakecomp::MaxBelievedDecel / LAUNCH_COMP_MAX_ACCEL
MAX_BELIEVED_LAT = 5.0
# Ranges the firmware accepts for settings 97, 123 and 125 (turn: brakecomp::MaxLateralGain).
SETTING_RANGE = {"brake": (0.0, 3.0), "launch": (0.0, 1.5), "turn": (0.0, 0.3)}

COP = re.compile(r"^DBG COP (\d+) (\S+) (\S+) (\S+) (\S+) (\S+)$")
BLC = re.compile(r"^DBG BLC (\d+) (\S+) (\S+) (\S+) (\S+)(?: (\S+) (\S+) (\S+))?$")
SLIP = re.compile(r"^DBG SLIP (\d+)" + r" (-?(?:\d+\.\d\d|nan))" * 3 + r" (-?\d+) (-?\d+)"
                  + r" (-?\d+\.\d\d)" * 2 + r" (-?\d+\.\d)" * 2 + "$")
DITHER = re.compile(r"^DBG DITHER (\d+) (\S+) (\S+)$")  # proposed: the firmware's own test pulses
NEUTRAL = re.compile(r"\*\* Neutral centre of pressure x=(-?[\d.]+) y=(-?[\d.]+) in \(load (\d+)\) \*\*")
MODES = ("LEAN", "REMOTE", "DISARM", "ASSIST")


def fnum(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return None if f != f else f


def clock_s(stamp):
    """'HH:MM:SS.mmm' -> seconds of the day (None if it is not one)."""
    try:
        h, m, s = stamp.split(":")
        return int(h) * 3600 + int(m) * 60 + float(s)
    except ValueError:
        return None


def parse_clock(text):
    """'13:37' or '13:37:20' -> seconds of the day."""
    parts = [float(p) for p in text.split(":")]
    while len(parts) < 3:
        parts.append(0.0)
    return parts[0] * 3600 + parts[1] * 60 + parts[2]


class Sample:
    __slots__ = ("clock", "ms", "mode", "rpmL", "rpmR", "speed", "turn", "x", "y", "total", "weight",
                 "a", "alat", "shift", "yawL", "yawR", "boot", "dv", "dw")

    def __init__(self, boot, ms):
        self.boot, self.ms = boot, ms
        self.clock = self.mode = self.rpmL = self.rpmR = self.speed = self.turn = None
        self.x = self.y = self.total = self.weight = self.a = self.alat = self.shift = None
        self.yawL = self.yawR = self.dv = self.dw = None


class Ride:
    """Everything the fit needs from one log: samples keyed by (boot, firmware ms) and the calibrations."""

    def __init__(self):
        self.samples = {}
        self.neutrals = []   # (clock, x, y, load)
        self.header = None

    def at(self, boot, ms):
        s = self.samples.get((boot, ms))
        if s is None:
            s = self.samples[(boot, ms)] = Sample(boot, ms)
        return s

    def ordered(self):
        return [self.samples[k] for k in sorted(self.samples)]


class _Boots:
    """Which power-on a line belongs to, from the offset between the laptop clock and
    the firmware's millis(): constant within one boot (to the radio's latency),
    different after a restart. A line whose offset disagrees is dropped unless three
    in a row agree on a new one, so one garbled number cannot start a boot."""

    TOLERANCE_S = 3.0
    CONFIRM = 3

    def __init__(self):
        self.known = []      # [offset, id] per boot seen
        self.current = None  # index into known
        self.pending = []

    def _match(self, off):
        for i, (o, _) in enumerate(self.known):
            if abs(off - o) <= self.TOLERANCE_S:
                return i
        return None

    def __call__(self, ms, clock):
        off = clock - ms / 1000.0
        if off < -43200:
            off += 86400  # the laptop clock passed midnight
        if self.current is not None and abs(off - self.known[self.current][0]) <= self.TOLERANCE_S:
            self.known[self.current][0] = off
            self.pending = []
            return self.known[self.current][1]
        self.pending.append(off)
        if self.current is not None and (len(self.pending) < self.CONFIRM or
                                         max(self.pending) - min(self.pending) > self.TOLERANCE_S):
            if max(self.pending) - min(self.pending) > self.TOLERANCE_S:
                self.pending = [off]
            return None
        self.pending = []
        i = self._match(off)
        if i is None:
            self.known.append([off, len(self.known)])
            i = len(self.known) - 1
        self.current = i
        return self.known[i][1]


def read_tap(lines):
    """Tap CSV lines (header first) -> Ride."""
    ride = Ride()
    boots = _Boots()
    header = None
    for raw in lines:
        raw = raw.rstrip("\r\n")
        if not raw:
            continue
        if header is None:
            header = raw.split(",")
            ride.header = header
            idx = {name: i for i, name in enumerate(header)}
            continue
        stamp, _, rest = raw.partition(",")
        clock = clock_s(stamp)
        if clock is None:
            continue
        fields = raw.split(",")
        if len(fields) == len(header) and fields[1].isdigit() and fields[-1] in MODES:
            ms = int(fields[idx["time_ms"]])
            boot = boots(ms, clock)
            if boot is None:
                continue
            s = ride.at(boot, ms)
            s.clock = clock
            s.mode = fields[-1]
            s.rpmL = fnum(fields[idx["leftActualRPM"]])
            s.rpmR = fnum(fields[idx["rightActualRPM"]])
            s.speed = fnum(fields[idx["speed"]])
            s.turn = fnum(fields[idx["turn"]])
            s.weight = fnum(fields[idx["userWeight"]])
            continue
        text = rest.strip()
        m = COP.match(text)
        if m:
            boot = boots(int(m[1]), clock)
            if boot is None:
                continue
            s = ride.at(boot, int(m[1]))
            s.clock = s.clock or clock
            s.x, s.y, s.total = fnum(m[2]), fnum(m[3]), fnum(m[6])
            continue
        m = BLC.match(text)
        if m:
            boot = boots(int(m[1]), clock)
            if boot is None:
                continue
            s = ride.at(boot, int(m[1]))
            s.clock = s.clock or clock
            s.a, s.shift = fnum(m[2]), fnum(m[3])
            if m[6] is not None:
                s.alat = fnum(m[6])
            continue
        m = SLIP.match(text)
        if m:
            boot = boots(int(m[1]), clock)
            if boot is None:
                continue
            s = ride.at(boot, int(m[1]))
            s.clock = s.clock or clock
            s.yawL, s.yawR = fnum(m[3]), fnum(m[4])
            continue
        m = DITHER.match(text)
        if m:
            boot = boots(int(m[1]), clock)
            if boot is None:
                continue
            s = ride.at(boot, int(m[1]))
            s.dv, s.dw = fnum(m[2]), fnum(m[3])
            continue
        m = NEUTRAL.search(text)
        if m:
            ride.neutrals.append((clock, float(m[1]), float(m[2]), int(m[3])))
    return ride


def read_sd(path):
    """An SD card log -> Ride, through sd_decode's tap-format lines (50 Hz, nothing dropped)."""
    import sd_decode
    return read_tap(sd_decode.tap_lines(sd_decode.read(path), os.path.basename(path)))


def load(path):
    if path.lower().endswith(".bin"):
        return read_sd(path)
    with open(path, encoding="utf-8", errors="replace") as f:
        return read_tap(f)


# ---------------------------------------------------------------- the 50 ms grid
class Track:
    """One boot's samples on the 50 ms telemetry grid, gaps as None. Index i is
    firmware time t0 + 50 i ms. Derived per step:
      v     mean wheel speed, m/s (forward positive)
      araw  (v[i] - v[i-1]) / 0.05: the acceleration with no filter (lag 25 ms)
      a     the firmware's filtered acceleration (DBG BLC), else araw low-passed like it
      yaw   chair turn rate, rad/s, positive left: the VESC gyros' mean, else the wheels
      alat  v * yaw, m/s^2, positive = toward the rider's left (body thrown right, x up)
    """

    def __init__(self, samples):
        samples = [s for s in samples if s.ms is not None]
        self.t0 = samples[0].ms
        n = (samples[-1].ms - self.t0) // STEP_MS + 1
        self.n = n
        cols = ("clock", "mode", "x", "y", "total", "weight", "a_fw", "shift", "speed", "turn", "rpmL", "rpmR",
                "yawL", "yawR", "dv", "dw")
        for c in cols:
            setattr(self, c, [None] * n)
        for s in samples:
            i = int(round((s.ms - self.t0) / STEP_MS))
            if not 0 <= i < n:
                continue
            self.clock[i], self.mode[i] = s.clock, s.mode
            self.x[i], self.y[i], self.total[i], self.weight[i] = s.x, s.y, s.total, s.weight
            self.a_fw[i], self.shift[i], self.speed[i], self.turn[i] = s.a, s.shift, s.speed, s.turn
            self.rpmL[i], self.rpmR[i], self.yawL[i], self.yawR[i] = s.rpmL, s.rpmR, s.yawL, s.yawR
            self.dv[i], self.dw[i] = s.dv, s.dw
        self.v = [None if l is None or r is None else 0.5 * (l + r) * MPS_PER_RPM
                  for l, r in zip(self.rpmL, self.rpmR)]
        self.araw = [None] * n
        for i in range(1, n):
            if self.v[i] is not None and self.v[i - 1] is not None:
                d = (self.v[i] - self.v[i - 1]) / (STEP_MS / 1000.0)
                self.araw[i] = max(-10.0, min(10.0, d))
        # The firmware's estimate where logged; between, the same 90 ms low-pass run on araw.
        self.a = [None] * n
        k = (STEP_MS / 1000.0) / (FILTER_TAU_S + STEP_MS / 1000.0)
        f = None
        for i in range(n):
            if self.a_fw[i] is not None:
                f = self.a_fw[i]
            elif self.araw[i] is not None:
                f = self.araw[i] if f is None else f + k * (self.araw[i] - f)
            else:
                f = None
            self.a[i] = f
        self.yaw, self.alat = [None] * n, [None] * n
        for i in range(n):
            g = [y for y in (self.yawL[i], self.yawR[i]) if y is not None]
            if g:
                self.yaw[i] = sum(g) / len(g)
            elif self.rpmL[i] is not None and self.rpmR[i] is not None:
                self.yaw[i] = (self.rpmR[i] - self.rpmL[i]) * MPS_PER_RPM / TRACK_M
            if self.yaw[i] is not None and self.v[i] is not None:
                self.alat[i] = self.v[i] * self.yaw[i]
        # Fill single missing samples by the mean of their neighbours (the link drops
        # about 30% of lines; one 50 ms hole in a smooth signal costs little).
        for name in ("x", "y", "v", "a", "alat", "araw", "dv", "dw"):
            col = getattr(self, name)
            for i in range(1, n - 1):
                if col[i] is None and col[i - 1] is not None and col[i + 1] is not None:
                    col[i] = 0.5 * (col[i - 1] + col[i + 1])
        for i in range(1, n - 1):
            if self.mode[i] is None and self.mode[i - 1] == self.mode[i + 1]:
                self.mode[i] = self.mode[i - 1]
            if self.clock[i] is None and self.clock[i - 1] is not None:
                self.clock[i] = self.clock[i - 1] + STEP_MS / 1000.0


def tracks(ride, start=None, end=None):
    """The ride's boots as Tracks, cut to [start, end] seconds of the laptop clock."""
    by_boot = {}
    for s in ride.ordered():
        if start is not None and (s.clock is None or s.clock < start):
            continue
        if end is not None and (s.clock is None or s.clock > end):
            continue
        by_boot.setdefault(s.boot, []).append(s)
    return [Track(v) for _, v in sorted(by_boot.items()) if len(v) > 20]


# ---------------------------------------------------------------- least squares
def solve(A, b, ridge=1e-9):
    """A x = b for a small dense symmetric system (Gaussian elimination, partial pivoting)."""
    n = len(b)
    M = [list(A[i]) + [b[i]] for i in range(n)]
    scale = max(1e-12, max(abs(M[i][i]) for i in range(n)))
    for i in range(n):
        M[i][i] += ridge * scale
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-15:
            return None
        M[c], M[p] = M[p], M[c]
        for r in range(c + 1, n):
            f = M[r][c] / M[c][c]
            if f:
                for k in range(c, n + 1):
                    M[r][k] -= f * M[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (M[r][n] - sum(M[r][k] * x[k] for k in range(r + 1, n))) / M[r][r]
    return x


class Normal:
    """Running X'X (upper triangle) and X'y, so blocks of samples can be summed and resampled."""

    def __init__(self, k):
        self.k, self.n = k, 0
        self.xx = [[0.0] * k for _ in range(k)]
        self.xy = [0.0] * k

    def add(self, row, y):
        k = self.k
        for i in range(k):
            ri = row[i]
            if ri:
                xi = self.xx[i]
                for j in range(i, k):
                    xi[j] += ri * row[j]
                self.xy[i] += ri * y
        self.n += 1

    def merge(self, other, times=1):
        for i in range(self.k):
            a, b = self.xx[i], other.xx[i]
            for j in range(i, self.k):
                a[j] += times * b[j]
            self.xy[i] += times * other.xy[i]
        self.n += times * other.n

    def full(self):
        return [[self.xx[min(i, j)][max(i, j)] for j in range(self.k)] for i in range(self.k)]

    def fit(self):
        if self.n <= self.k:
            return None
        return solve(self.full(), self.xy)


def fade(v):
    """The firmware's speed fade: 0 at or below 0.2 m/s, 1 from 0.5 m/s."""
    if v is None or v <= FADE_START_MS:
        return 0.0
    return min((v - FADE_START_MS) / (FADE_FULL_MS - FADE_START_MS), 1.0)


def regimes(t, i, accel):
    """(brake, launch, lateral) regressors at step i: the acceleration split by sign
    the way the firmware splits it (braking while slowing, launch while speeding up).
    No speed fade: the fade is how the firmware chooses to apply its shift, not how
    the body moves; the body is thrown by the whole deceleration. `accel` is the series
    the fit uses; the sign gate uses the firmware's smooth estimate, so one noisy
    unfiltered sample cannot flip a step between brake and launch."""
    a, gate, lat = accel[i], t.a[i], t.alat[i]
    if a is None or gate is None or lat is None:
        return None
    brake = max(-MAX_BELIEVED, a) if gate < 0 else 0.0
    launch = min(MAX_BELIEVED, a) if gate > 0 else 0.0
    return (brake, launch, max(-MAX_BELIEVED_LAT, min(MAX_BELIEVED_LAT, lat)))


# ---------------------------------------------------------------- estimators
BLOCK_S = 10.0  # bootstrap block length: longer than any one manoeuvre
NAN = float("nan")


def _usable(t, i, modes=("LEAN",)):
    """In LEAN (or the given modes) and rolling forward faster than the VESC dead band
    (below 0.2 m/s the measured speed, and so the acceleration, stops meaning much)."""
    return t.mode[i] in modes and t.v[i] is not None and t.v[i] > FADE_START_MS


def _blocks_of(t):
    per = int(BLOCK_S * 1000 / STEP_MS)
    return [range(b0, min(b0 + per, t.n)) for b0 in range(0, t.n, per)]


def naive_blocks(T, modes=("LEAN",)):
    """Levels: y on (brake, launch, 1) and x on (lateral, 1), one Normal pair per 10 s
    block. Each block's own intercept is removed in _naive_gains (posture and neutral
    drift between calibrations)."""
    blocks = []
    for t in T:
        for rows in _blocks_of(t):
            fy, fx = Normal(3), Normal(2)
            for i in rows:
                if not _usable(t, i, modes) or t.y[i] is None or t.x[i] is None:
                    continue
                r = regimes(t, i, t.a)
                if r is None:
                    continue
                fy.add((r[0], r[1], 1.0), t.y[i])
                fx.add((r[2], 1.0), t.x[i])
            blocks.append((fy, fx))
    return blocks


def naive_gains(blocks):
    """Pooled within-block slopes. y = ... + beta * a: braking (a < 0) throws y up, so
    the brake gain is -beta; launch leaves y behind (down), so -beta again; a left
    turn's lateral acceleration (> 0) throws x up, so the turn gain is +beta."""
    syy, sy = [[0.0, 0.0], [0.0, 0.0]], [0.0, 0.0]
    sxx = sx = 0.0
    for fy, fx in blocks:
        if fy.n > 3:
            m = fy.n
            mean = [fy.xx[i][2] / m for i in range(2)]
            ym = fy.xy[2] / m
            for i in range(2):
                for j in range(2):
                    syy[i][j] += fy.xx[min(i, j)][max(i, j)] - m * mean[i] * mean[j]
                sy[i] += fy.xy[i] - m * mean[i] * ym
        if fx.n > 3:
            m = fx.n
            mean = fx.xx[0][1] / m
            sxx += fx.xx[0][0] - m * mean * mean
            sx += fx.xy[0] - mean * fx.xy[1]
    b = solve(syy, sy) if syy[0][0] > 0 and syy[1][1] > 0 else None
    b = b or [NAN, NAN]
    return {"brake": -b[0], "launch": -b[1], "turn": sx / sxx if sxx > 0 else NAN}


AR_LAGS = 6   # 300 ms of the CoP's own past: longer than the 150-250 ms lean-to-wheel delay
B_LAGS = 4    # 200 ms of body response to each acceleration
LEAD = 1      # one step AHEAD of the logged acceleration (see arx_blocks)
SPAN = AR_LAGS + B_LAGS
TAPS = LEAD + SPAN + 1    # acceleration terms per regime, j = -LEAD..SPAN
AT_250MS = LEAD + 5       # index of the 250 ms point in arx_response()


class Moments:
    """Running Z'X and Z'y for an instrumental-variable fit (Z = X gives least squares)."""

    def __init__(self, k):
        self.k, self.n = k, 0
        self.zx = [[0.0] * k for _ in range(k)]
        self.zy = [0.0] * k

    def add(self, z, x, y):
        for i in range(self.k):
            zi = z[i]
            if zi:
                row = self.zx[i]
                for j in range(self.k):
                    row[j] += zi * x[j]
                self.zy[i] += zi * y
        self.n += 1

    def merge(self, other):
        for i in range(self.k):
            a, b = self.zx[i], other.zx[i]
            for j in range(self.k):
                a[j] += b[j]
            self.zy[i] += other.zy[i]
        self.n += other.n

    def fit(self):
        if self.n <= 2 * self.k:
            return None
        return solve(self.zx, self.zy)


def arx_blocks(T, accel_name="a", iv=True):
    """Prediction-error fit (ARX) in first differences, one Moments pair per 10 s block.

      dy(t) = sum_i phi_i dy(t-i) + sum_j [bb_j dbrake(t-j) + bl_j dlaunch(t-j)] + e(t)
      dx(t) = sum_i psi_i dx(t-i) + sum_j bt_j dlat(t-j) + e(t)

    i = 1..AR_LAGS, j = -LEAD..SPAN. Why the loop does not fool it: the wheels answer a
    lean 150-250 ms later (measured on 203 brake onsets, 2026-12-08), so the
    acceleration up to one step AHEAD was set by leans at least two steps back,
    which the dy(t-i) terms already carry. What is left in e(t), the rider's new
    intent this step, has not yet moved the wheels, so it is uncorrelated with every
    regressor. The lead term is needed because the logged acceleration is the
    firmware's 90 ms low-pass: the body moves with the real acceleration, which the
    logged one shows a step later. The body's gain to a steady acceleration is
    sum(b) / (1 - sum(phi)): the intent's filter applies to the body's response too.

    iv: the CoP's sensor noise, differenced, correlates the error with dy(t-1), which
    biases phi. With iv the dy lags are instrumented by dy(t-2..t-AR_LAGS-1), which
    that noise does not reach. Rows need their whole history (one-step gaps filled)."""
    blocks = []
    for t in T:
        accel = getattr(t, accel_name)
        reg = [regimes(t, i, accel) if _usable(t, i) else None for i in range(t.n)]
        for rows in _blocks_of(t):
            fy = Moments(AR_LAGS + 2 * TAPS)
            fx = Moments(AR_LAGS + TAPS)
            for i in rows:
                first = i - max(SPAN, AR_LAGS + 1) - 1
                if first < 0 or i + LEAD >= t.n:
                    continue
                w = range(first, i + LEAD + 1)
                if any(reg[k] is None or t.y[k] is None or t.x[k] is None for k in w):
                    continue
                dy = [t.y[i - k] - t.y[i - k - 1] for k in range(1, AR_LAGS + 2)]
                dx = [t.x[i - k] - t.x[i - k - 1] for k in range(1, AR_LAGS + 2)]
                db = [reg[i - j][0] - reg[i - j - 1][0] for j in range(-LEAD, SPAN + 1)]
                dl = [reg[i - j][1] - reg[i - j - 1][1] for j in range(-LEAD, SPAN + 1)]
                dt = [reg[i - j][2] - reg[i - j - 1][2] for j in range(-LEAD, SPAN + 1)]
                xy, xx = dy[:AR_LAGS] + db + dl, dx[:AR_LAGS] + dt
                zy = (dy[1:] if iv else dy[:AR_LAGS]) + db + dl
                zx = (dx[1:] if iv else dx[:AR_LAGS]) + dt
                fy.add(zy, xy, t.y[i] - t.y[i - 1])
                fx.add(zx, xx, t.x[i] - t.x[i - 1])
            blocks.append((fy, fx))
    return blocks


def _arx_coefficients(blocks):
    fy, fx = Moments(AR_LAGS + 2 * TAPS), Moments(AR_LAGS + TAPS)
    for by, bx in blocks:
        fy.merge(by)
        fx.merge(bx)
    return fy.fit(), fx.fit()


def arx_gains(blocks):
    """The full (steady-state) gains, setting units."""
    cy, cx = _arx_coefficients(blocks)
    out = {"brake": NAN, "launch": NAN, "turn": NAN}
    if cy:
        den = 1.0 - sum(cy[:AR_LAGS])
        out["brake"] = -sum(cy[AR_LAGS:AR_LAGS + TAPS]) / den
        out["launch"] = -sum(cy[AR_LAGS + TAPS:]) / den
    if cx:
        out["turn"] = sum(cx[AR_LAGS:]) / (1.0 - sum(cx[:AR_LAGS]))
    return out


def _step(phi, b):
    """Step response of the fitted difference equation, one value per 50 ms from -LEAD."""
    out, d = [], []
    for k in range(len(b)):
        d.append(b[k] + sum(phi[i] * d[k - 1 - i] for i in range(len(phi)) if k - 1 - i >= 0))
        out.append(sum(d))
    return out


def arx_response(blocks):
    """The body's step response to each acceleration, inches per m/s^2, at steps
    -LEAD..SPAN (index AT_250MS is 250 ms after the logged acceleration steps)."""
    cy, cx = _arx_coefficients(blocks)
    res = {}
    if cy:
        phi = cy[:AR_LAGS]
        res["brake"] = [-v for v in _step(phi, cy[AR_LAGS:AR_LAGS + TAPS])]
        res["launch"] = [-v for v in _step(phi, cy[AR_LAGS + TAPS:])]
    if cx:
        res["turn"] = _step(cx[:AR_LAGS], cx[AR_LAGS:])
    return res


def arx_fast_gains(blocks):
    """The gains 250 ms into a steady acceleration: what the firmware's instant shift
    should match before the rider's own (voluntary) correction can arrive."""
    res = arx_response(blocks)
    return {k: (res[k][AT_250MS] if k in res else NAN) for k in ("brake", "launch", "turn")}


def dither_blocks(T, modes=("LEAN",)):
    """Instrumental-variable fit on the firmware's own test pulses (DBG DITHER), per 10 s block.

      dy(t) = sum_j b_j da(t-j) + intent,   instruments dd(t-j)   (j = -LEAD..B_LAGS+1)
      dx(t) = sum_j c_j dlat(t-j) + intent, instruments d(dw * v)(t-j)

    The pulses are random and the firmware's, not the rider's: whatever the rider
    intends is uncorrelated with them, so this is the one estimator here that the
    loop cannot bias, whatever the rider does more than ~200 ms later. Forward is one
    gain for small pulses either way (braking and launch are not split)."""
    lags = range(-LEAD, B_LAGS + 2)
    k = len(lags)
    blocks = []
    for t in T:
        ok = [_usable(t, i, modes) and t.a[i] is not None and t.alat[i] is not None and t.dv[i] is not None
              and t.dw[i] is not None for i in range(t.n)]
        z_lat = [None if t.dw[i] is None or t.v[i] is None else t.dw[i] * t.v[i] for i in range(t.n)]
        for rows in _blocks_of(t):
            fy, fx = Moments(k), Moments(k)
            for i in rows:
                lo, hi = i - B_LAGS - 2, i + LEAD
                if lo < 0 or hi >= t.n or not all(ok[j] for j in range(lo, hi + 1)):
                    continue
                if t.y[i] is None or t.y[i - 1] is None or t.x[i] is None or t.x[i - 1] is None:
                    continue
                xa = [t.a[i - j] - t.a[i - j - 1] for j in lags]
                za = [t.dv[i - j] - t.dv[i - j - 1] for j in lags]
                xl = [t.alat[i - j] - t.alat[i - j - 1] for j in lags]
                zl = [z_lat[i - j] - z_lat[i - j - 1] for j in lags]
                fy.add(za, xa, t.y[i] - t.y[i - 1])
                fx.add(zl, xl, t.x[i] - t.x[i - 1])
            blocks.append((fy, fx))
    return blocks


def dither_gains(blocks):
    k = len(range(-LEAD, B_LAGS + 2))
    fy, fx = Moments(k), Moments(k)
    for by, bx in blocks:
        fy.merge(by)
        fx.merge(bx)
    cy, cx = fy.fit(), fx.fit()
    fwd = -sum(cy) if cy else NAN
    return {"brake": fwd, "launch": fwd, "turn": sum(cx) if cx else NAN}


STEADY_STEPS, STEADY_TOL = 4, 0.2   # "steady": every regressor within 0.2 m/s^2 of where it was 200 ms ago


def still_gains(T, modes=("REMOTE",)):
    """The rider sat still on purpose while the chair drove itself: the intent is a
    constant, so a plain regression is unbiased, provided the body has caught up with
    the acceleration. Only steady stretches (each acceleration within STEADY_TOL of its
    value STEADY_STEPS back) and one intercept per boot (the posture), not per block:
    a per-block line through the ramps, where the body still lags, tilts the slope."""
    syy, sy = [[0.0, 0.0], [0.0, 0.0]], [0.0, 0.0]
    sxx = sx = 0.0
    for t in T:
        reg = [regimes(t, i, t.a) if _usable(t, i, modes) else None for i in range(t.n)]
        by, bx = Normal(3), Normal(2)
        for i in range(STEADY_STEPS, t.n):
            r, r0 = reg[i], reg[i - STEADY_STEPS]
            if r is None or r0 is None or t.y[i] is None or t.x[i] is None:
                continue
            if any(abs(r[k] - r0[k]) > STEADY_TOL for k in range(3)):
                continue
            by.add((r[0], r[1], 1.0), t.y[i])
            bx.add((r[2], 1.0), t.x[i])
        if by.n > 3:
            m = by.n
            mean = [by.xx[i][2] / m for i in range(2)]
            for i in range(2):
                for j in range(2):
                    syy[i][j] += by.xx[min(i, j)][max(i, j)] - m * mean[i] * mean[j]
                sy[i] += by.xy[i] - mean[i] * by.xy[2]
        if bx.n > 3:
            mean = bx.xx[0][1] / bx.n
            sxx += bx.xx[0][0] - bx.n * mean * mean
            sx += bx.xy[0] - mean * bx.xy[1]
    b = solve(syy, sy) if syy[0][0] > 0 and syy[1][1] > 0 else None
    b = b or [NAN, NAN]
    return {"brake": -b[0], "launch": -b[1], "turn": sx / sxx if sxx > 0 else NAN}


def bootstrap(blocks, gains_fn, rounds=200, seed=1):
    """Block bootstrap over the 10 s blocks. Returns {gain: (p10, p90)}."""
    rng = random.Random(seed)
    blocks = [b for b in blocks if b[0].n or b[1].n]
    if len(blocks) < 5:
        return {}
    draws = {"brake": [], "launch": [], "turn": []}
    for _ in range(rounds):
        pick = [blocks[rng.randrange(len(blocks))] for _ in range(len(blocks))]
        g = gains_fn(pick)
        for name in draws:
            if g[name] == g[name]:
                draws[name].append(g[name])
    out = {}
    for name, d in draws.items():
        if len(d) >= rounds // 2:
            d.sort()
            out[name] = (d[int(0.1 * (len(d) - 1))], d[int(0.9 * (len(d) - 1))])
    return out


# Onsets: a hard brake or launch the wheels have just started, or a turn building up.
EVENT_PRE, EVENT_POST = 2, 5        # steps before / after the onset in each event's fit (100 ms, 250 ms)
ONSET = {"brake": 0.8, "launch": 0.8, "turn": 1.0}   # m/s^2 the filtered acceleration must pass and hold
QUIET = 0.3                          # ... having been under this just before


def find_events(t, kind):
    """Onset steps: the firmware's filtered acceleration (lateral for turns) was quiet
    for 150 ms and then passed ONSET[kind] in the regime's direction and stayed there
    for 100 ms, while rolling forward in LEAN."""
    out, i = [], 3
    sign = -1.0 if kind == "brake" else 1.0
    while i < t.n - EVENT_POST - 1:
        def val(k):
            if kind == "turn":
                return None if t.alat[k] is None else abs(t.alat[k])
            return None if t.a[k] is None else sign * t.a[k]
        cur = val(i)
        if cur is None or t.mode[i] != "LEAN" or t.v[i] is None:
            i += 1
            continue
        moving = t.v[i] > (0.6 if kind != "launch" else -0.1)
        before = [val(k) for k in range(i - 3, i)]
        after = [val(k) for k in (i + 1, i + 2)]
        if (moving and cur > ONSET[kind] and None not in before and max(before) < QUIET and
                None not in after and min(after) > ONSET[kind]):
            # The onset is the last quiet step: the acceleration began rising after it.
            out.append(i - 1)
            i += 20
            continue
        i += 1
    return out


def event_fit(T, kind):
    """Pooled -C over events: y (x for turns) = alpha_e + beta_e * tau + beta * a(tau), per
    event a line (a lean still being ramped is absorbed by it), one common beta. Returns
    (gain, events used, per-event list for the bootstrap)."""
    rows = []
    for t in T:
        for e in find_events(t, kind):
            seg = []
            for k in range(e - EVENT_PRE, e + EVENT_POST + 1):
                if kind == "turn":
                    r, c = t.alat[k], t.x[k]
                    r = None if r is None else r * fade(t.v[k])
                else:
                    r, c = t.a[k], t.y[k]
                if r is None or c is None:
                    seg = None
                    break
                seg.append((k - e, r, c))
            if seg:
                rows.append(seg)
    return rows


def event_gain(rows, kind):
    """Within-event (line removed) regression of the CoP on the acceleration."""
    sxx = sxy = 0.0
    for seg in rows:
        n = len(seg)
        # Project out [1, tau] from both the regressor and the CoP.
        st = sum(s[0] for s in seg)
        stt = sum(s[0] * s[0] for s in seg)
        det = n * stt - st * st
        def resid(vals):
            sv = sum(vals)
            stv = sum(s[0] * v for s, v in zip(seg, vals))
            a0 = (stt * sv - st * stv) / det
            a1 = (n * stv - st * sv) / det
            return [v - a0 - a1 * s[0] for s, v in zip(seg, vals)]
        ra = resid([s[1] for s in seg])
        rc = resid([s[2] for s in seg])
        sxx += sum(v * v for v in ra)
        sxy += sum(u * v for u, v in zip(ra, rc))
    if sxx <= 0:
        return NAN
    beta = sxy / sxx
    return beta if kind == "turn" else -beta


def event_gains(T, rounds=200, seed=1):
    rng = random.Random(seed)
    out = {}
    for kind in ("brake", "launch", "turn"):
        rows = event_fit(T, kind)
        g = event_gain(rows, kind)
        ci = None
        if len(rows) >= 10 and rounds:
            d = sorted(event_gain([rows[rng.randrange(len(rows))] for _ in rows], kind) for _ in range(rounds))
            ci = (d[int(0.1 * (rounds - 1))], d[int(0.9 * (rounds - 1))])
        out[kind] = (g, len(rows), ci)
    return out


# ---------------------------------------------------------------- simulator
def simulate(seconds=600.0, body=(0.4, 0.25, 0.6), comp=(0.2, 0.2, 0.235), body_tau=0.12, drop=0.3,
             react=0.0, noise=0.02, seed=7, truth=None, dither=(0.0, 0.0), still=False):
    """A chair and rider in closed loop, written out as tap-log lines (header first),
    so the estimators can be checked against KNOWN body gains.

    body  = (brake, launch, turn) true false-lean gains, inches per m/s^2
    comp  = the gains the simulated firmware compensates with (97, 123, 125)
    body_tau  the body's lag behind the acceleration, s (a first-order sway)
    drop  fraction of telemetry lines the simulated radio loses, each line on its own
    react  how much the rider eases the lean as speed builds (voluntary feedback, inches per m/s)
    dither (m/s, rad/s): a known random +/- step the firmware adds to the speed and
           turn-rate targets, held 150-400 ms, only rolling forward faster than 0.5 m/s;
           logged as 'DBG DITHER ms dv dw' (a proposed line, docs/AUTO-LEAN-COMP.md)
    still  the rider sits still on purpose and the chair drives a script by itself in
           REMOTE: speed up, cruise, brake, then a circle each way (the court procedure)

    The rider picks a new forward target (go / coast / brake) and side target every
    1-3 s and moves toward it with a 0.2 s lag; the lean reaches the wheels 100 ms
    later through a speed command with a 0.15 s motor lag and a 3 m/s^2 limit; the
    acceleration estimate is the firmware's (20 ms frames, 90 ms low-pass)."""
    rng = random.Random(seed)
    cb, cl, ct = body
    kb, kl, kt = comp
    dt, delay_steps = 0.005, 20
    reach, vmax, wmax = 1.8, 4.0, 2.0
    yi = xi = yt = xt = 0.0
    yb = xb = 0.0
    v = w = 0.0
    a_true = 0.0
    cmd_queue = [(0.0, 0.0)] * delay_steps
    a_filt = lat_filt = 0.0
    last_frame_v = 0.0
    next_pick = 0.0
    dv_d = dw_d = 0.0
    next_dither = 0.0
    lines = ["host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,"
             "leftSmoothedRPM,rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,leftBoostCurrent,"
             "rightBoostCurrent,mode"]
    steps = int(seconds / dt)
    for n in range(steps):
        t = n * dt
        if t >= next_pick:
            r = rng.random()
            yt = 1.6 if r < 0.45 else (-1.4 if r < 0.75 else 0.0)
            xt = rng.choice((0.0, 0.0, 1.2, -1.2, 0.6, -0.6))
            next_pick = t + rng.uniform(1.0, 3.0)
        if still:
            # Sitting still on purpose: a slow 0.1 in sway, nothing more.
            yt, xt = rng.gauss(0.0, 0.1), rng.gauss(0.0, 0.1)
            next_pick = t + 1.0
        yi += dt / 0.2 * ((yt - react * max(v, 0.0)) - yi)
        xi += dt / 0.2 * (xt - xi)
        # The body: braking (a < 0) throws it forward (y up), launch leaves it behind,
        # a left turn (alat > 0) throws it right (x up).
        alat = v * w
        target_b = cb * (-a_true) if a_true < 0 else -cl * a_true
        yb += dt / body_tau * (target_b - yb)
        xb += dt / body_tau * (ct * alat - xb)
        y = yi + yb + rng.gauss(0.0, noise)
        x = xi + xb + rng.gauss(0.0, noise)
        # Firmware: acceleration from 20 ms wheel frames through the 90 ms low-pass.
        if n % 4 == 0:
            fdt = 4 * dt
            a_filt += fdt / (FILTER_TAU_S + fdt) * ((v - last_frame_v) / fdt - a_filt)
            lat_filt = v * w
            last_frame_v = v
        f = fade(v)
        brake_shift = kb * min(max(-a_filt, 0.0), MAX_BELIEVED) * f
        launch_shift = min(kl * min(max(a_filt, 0.0), MAX_BELIEVED), 1.0)
        lat_shift = max(-1.0, min(1.0, -kt * lat_filt * f))
        y_used = y - brake_shift + launch_shift
        x_used = x + lat_shift
        speed_cmd = max(-1.0, min(1.0, y_used / reach))
        turn_cmd = max(-1.0, min(1.0, -x_used / reach))  # lean left (x < 0) turns left (w > 0)
        cmd_queue.append((speed_cmd, turn_cmd))
        sc, tc = cmd_queue.pop(0)
        if still:
            # The script, 20 s per lap: 2 s still, speed up to 2 m/s, 5 s cruise, brake to a
            # stop, then 8 s of a circle at 1.5 m/s, left on even laps and right on odd.
            lap, ph = divmod(t, 20.0)
            sc = 0.0 if ph < 2 else (0.5 if ph < 9 else (0.0 if ph < 12 else 0.375))
            tc = 0.0 if ph < 12 else (0.5 if int(lap) % 2 == 0 else -0.5)
        if t >= next_dither:
            on = v > 0.5
            dv_d = rng.choice((-1.0, 1.0)) * dither[0] if on else 0.0
            dw_d = rng.choice((-1.0, 1.0)) * dither[1] if on else 0.0
            next_dither = t + rng.uniform(0.15, 0.4)
        v_target = max(0.0, sc) * vmax if sc > 0 else sc * vmax * 0.3
        v_target += dv_d
        dv = (v_target - v) / 0.15 * dt
        dv = max(-3.0 * dt, min(3.0 * dt, dv))
        a_true = dv / dt
        v += dv
        w += (tc * wmax + dw_d - w) / 0.15 * dt
        if n % 10 == 0:  # 50 ms telemetry
            ms = 10000 + int(round(t * 1000))
            clock = 12 * 3600 + t
            stamp = f"{int(clock // 3600):02d}:{int(clock % 3600 // 60):02d}:{clock % 60:06.3f}"
            rpm = v / MPS_PER_RPM
            half = w * TRACK_M / 2 / MPS_PER_RPM
            out = [
                f"{stamp},{ms},0,0,0,0,1000,650,{speed_cmd:.4f},{turn_cmd:.4f},0,0,0,0,0,"
                f"{rpm - half:.2f},{rpm + half:.2f},0,0,LEAN",
                f"{stamp},DBG COP {ms} {x:.2f} {y:.2f} {x:.2f} {y:.2f} 1000",
            ]
            if still:
                out[0] = out[0].replace(",LEAN", ",REMOTE")
            if dither != (0.0, 0.0):
                out.append(f"{stamp},DBG DITHER {ms} {dv_d:.3f} {dw_d:.3f}")
            if abs(v) > FADE_START_MS:
                out.append(f"{stamp},DBG BLC {ms} {a_filt:.2f} {brake_shift:.2f} {y:.2f} {y - brake_shift:.2f} "
                           f"{lat_filt:.2f} {x:.2f} 0.00")
                out.append(f"{stamp},DBG SLIP {ms} {w:.2f} {w:.2f} {w:.2f} 0 0 0.00 0.00 0.0 0.0")
            lines.extend(l for l in out if rng.random() >= drop)
            if truth is not None:
                truth[ms] = (yi, xi)
    return lines


# ---------------------------------------------------------------- report
MAX_STEP = 0.1   # a proposal never moves a gain further than this from what is in force


def hhmm(sec):
    sec %= 86400
    return f"{int(sec // 3600):02d}:{int(sec % 3600 // 60):02d}:{int(sec % 60):02d}"


def riders(ride):
    """Lines describing who sat when: each calibration (neutral press) and, until the
    next one, the plate load and the minutes spent rolling in LEAN. The plate load is
    in the firmware's counts, not kg, and moves with the empty-plate baseline and the
    feet; use it to tell riders apart, never as a mass."""
    cal = sorted(ride.neutrals)
    if not cal:
        return ["no calibrations in this log"]
    out = ["calibration  neutral x/y (in)   load   then: LEAN rolling   median plate load"]
    samples = [s for s in ride.ordered() if s.clock is not None]
    samples.sort(key=lambda s: s.clock)
    j = 0
    for n, (clock, x, y, load) in enumerate(cal):
        end = cal[n + 1][0] if n + 1 < len(cal) else float("inf")
        rolling, loads = 0, []
        while j < len(samples) and samples[j].clock < clock:
            j += 1
        k = j
        while k < len(samples) and samples[k].clock < end:
            s = samples[k]
            if s.mode == "LEAN" and s.rpmL is not None and s.rpmR is not None and \
                    abs(s.rpmL + s.rpmR) / 2 * MPS_PER_RPM > FADE_START_MS:
                rolling += 1
            if s.total is not None and s.total > 300:
                loads.append(s.total)
            k += 1
        loads.sort()
        med = f"{loads[len(loads) // 2]:.0f}" if loads else "-"
        out.append(f"{hhmm(clock)}     {x:+.2f}/{y:+.2f}     {load:5d}   {rolling * STEP_MS / 60000:5.1f} min          {med}")
    return out


def in_force_brake(T):
    """The braking gain the firmware was using, read back from DBG BLC (shift / decel)."""
    ratios = []
    for t in T:
        for i in range(t.n):
            a, sh, v = t.a_fw[i], t.shift[i], t.v[i]
            if a is not None and sh is not None and v is not None and a < -0.5 and sh > 0.02 and v > 0.6 \
                    and a > -MAX_BELIEVED + 0.1:
                ratios.append(sh / -a)
    if len(ratios) < 20:
        return None
    ratios.sort()
    return ratios[len(ratios) // 2]


def propose(fit, current, name=None):
    """The next value to ride: toward the fit, at most MAX_STEP from the current value,
    inside the setting's range (SETTING_RANGE, when the setting is named). None when
    the fit is missing."""
    if fit != fit or current is None:
        return None
    value = current + max(-MAX_STEP, min(MAX_STEP, fit - current))
    if name in SETTING_RANGE:
        lo, hi = SETTING_RANGE[name]
        value = max(lo, min(hi, value))
    return value


def report(T, current=None, rounds=200):
    names = ("brake", "launch", "turn")
    lines = []
    rows = sum(t.n for t in T)
    rolling = sum(1 for t in T for i in range(t.n) if _usable(t, i))
    still_rows = sum(1 for t in T for i in range(t.n) if _usable(t, i, ("REMOTE",)))
    dither_rows = sum(1 for t in T for i in range(t.n) if t.dv[i] is not None)
    lines.append(f"{len(T)} boot(s), {rows * STEP_MS / 60000:.1f} min of telemetry, "
                 f"{rolling * STEP_MS / 60000:.1f} min rolling forward in LEAN, "
                 f"{still_rows * STEP_MS / 60000:.1f} min rolling in REMOTE")
    table = []

    def row(label, g, ci=None, note=""):
        cells = [f"{g[k]:+.2f}" if g and g.get(k) == g.get(k) else "  -  " for k in names]
        if ci:
            cells = [c + (f" ({ci[k][0]:+.2f}..{ci[k][1]:+.2f})" if k in ci else "") for c, k in zip(cells, names)]
        table.append((label, cells, note))

    if still_rows > 100:
        row("still (rider sat still, REMOTE)", still_gains(T), note="unbiased; use this one")
    if dither_rows > 100:
        db = dither_blocks(T)
        row("dither (firmware test pulses)", dither_gains(db), bootstrap(db, dither_gains, rounds),
            "turn only; forward too noisy")
    ab = arx_blocks(T, "a", iv=False)
    used = sum(b[0].n for b in ab)
    if used > 200:
        row("arx, 250 ms (LEAN riding)", arx_fast_gains(ab), bootstrap(ab, arx_fast_gains, rounds),
            "turn: rough (reads 60-100% in sim); brake, launch: not reliable")
        row("arx, steady state", arx_gains(ab), None, "upper bound: includes the rider's corrections")
    else:
        table.append(("arx", ["  -  "] * 3, f"only {used} usable rows (needs 200+: 0.6 s unbroken)"))
    row("naive (biased by the loop)", naive_gains(naive_blocks(T)))
    ev = event_gains(T, rounds=0)
    row("events (onsets; biased at 20 Hz)", {k: v[0] for k, v in ev.items()},
        note="events: " + "/".join(str(v[1]) for v in ev.values()))
    brake_now = in_force_brake(T)
    now = dict(zip(names, current)) if current else {"brake": brake_now, "launch": None, "turn": None}
    table.append(("in force", [f"{now[k]:+.2f}" if now.get(k) is not None else "  ?  " for k in names],
                  "brake read back from DBG BLC" if not current else "from --current"))
    best = table[0] if table and table[0][0].startswith(("still", "dither")) else None
    if best and current:
        g = still_gains(T) if best[0].startswith("still") else dither_gains(dither_blocks(T))
        nxt = {k: propose(g[k], now[k], k) for k in names}
        capped = g["turn"] == g["turn"] and g["turn"] > SETTING_RANGE["turn"][1]
        table.append(("next ride (max step 0.1)", [f"{nxt[k]:+.2f}" if nxt[k] is not None else "  -  " for k in names],
                      "turn fit is above the firmware's 0.30 cap" if capped else ""))
    width = max(len(t[0]) for t in table)
    lines.append(f"{'':{width}}  {'brake (97)':22s}{'launch (123)':22s}{'turn (125)':22s}")
    for label, cells, note in table:
        lines.append(f"{label:{width}}  " + "".join(f"{c:22s}" for c in cells) + (f"  {note}" if note else ""))
    lines.append(f"arx rows used: {used} of {rolling} rolling steps (a row needs 0.6 s unbroken; the radio drops ~30%)")
    return lines


def main(argv=None):
    ap = argparse.ArgumentParser(description="Fit lean compensation gains (settings 97, 123, 125) from a ride log.")
    ap.add_argument("log", nargs="?", help="tap CSV (logs/live/*.csv) or SD card log (.BIN)")
    ap.add_argument("--from", dest="start", help="start, HH:MM[:SS] on the log's clock")
    ap.add_argument("--to", dest="end", help="end, HH:MM[:SS]")
    ap.add_argument("--riders", action="store_true", help="list calibrations and plate load, then stop")
    ap.add_argument("--current", help="gains in force, brake,launch,turn (e.g. 0.2,0.2,0.235): adds a limited next step")
    ap.add_argument("--rounds", type=int, default=200, help="bootstrap rounds (default 200)")
    ap.add_argument("--simulate", action="store_true", help="run the estimators on a simulated rider with known gains")
    a = ap.parse_args(argv)
    if a.simulate:
        for label, kw in (("ordinary riding, truth 0.40 / 0.25 / 0.60", {}),
                          ("rider sits still, chair drives (3 min)", {"still": True, "seconds": 180}),
                          ("ordinary riding + firmware dither", {"dither": (0.25, 0.3)})):
            print(f"== simulated: {label}")
            for line in report(tracks(read_tap(simulate(**kw))), rounds=50):
                print("   " + line)
        return 0
    if not a.log:
        ap.error("a log file is needed (or --simulate)")
    ride = load(a.log)
    if a.riders:
        print("\n".join(riders(ride)))
        return 0
    start = parse_clock(a.start) if a.start else None
    end = parse_clock(a.end) if a.end else None
    T = tracks(ride, start, end)
    if not T:
        print("no telemetry in that window")
        return 1
    current = [float(v) for v in a.current.split(",")] if a.current else None
    if current and len(current) != 3:
        ap.error("--current needs three numbers: brake,launch,turn")
    span = f"{a.start or 'start'}..{a.end or 'end'}"
    print(f"{os.path.basename(a.log)} {span}")
    print("\n".join(report(T, current, a.rounds)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
