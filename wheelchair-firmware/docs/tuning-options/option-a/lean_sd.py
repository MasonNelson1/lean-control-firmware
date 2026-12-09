"""Shared helpers for the Option A analysis: load a decoded SD CSV (48 Hz) and
replay the firmware's forward smoother (src/rpm_setpoint_pid.h) offline.
Plain Python (Windows Python has no numpy)."""
import csv, math, os

SD = os.environ.get("LEAN_SD", r"C:\Users\CharlesFriley\Projects\LEAN-Codebase\wheelchair-firmware\logs\sd")
L2R = 60.0 / (74.75 * 0.0254)        # wheel RPM per m/s (drive_constants.h)
MAX_ACCEL = 2.85 * 1.3               # m/s^2
MAX_SPEED = 4.91744
TRACK = 0.94                         # m
DEG_PER_RPM_HALF = (1.0 / L2R) / (TRACK / 2) * 180 / math.pi  # deg/s per RPM of half difference

def load(n):
    path = os.path.join(SD, "LEAN%04d.csv" % n)
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            d = {}
            for k, v in r.items():
                if k == "mode":
                    d[k] = v
                else:
                    try:
                        d[k] = float(v)
                    except ValueError:
                        d[k] = float("nan")
            d["t"] = d["time_ms"] / 1000.0
            rows.append(d)
    return rows

class Smoother:
    """Python copy of RPMSetpointPID::smoothRPM (rpm_setpoint_pid.h:79)."""
    def __init__(self, lowTau=0.08, highTau=0.1, ki=0.0, kd=0.5, filt=0.02, jerk=2500.0,
                 lowAccel=MAX_ACCEL, highAccel=MAX_ACCEL):
        self.p = dict(lowTau=lowTau, highTau=highTau, ki=ki, kd=kd, filt=filt, jerk=jerk,
                      lowAccel=lowAccel, highAccel=highAccel)
        self.reset()
    def reset(self):
        self.rpm = self.acc = self.integ = self.frate = 0.0
        self.prev = 0.0; self.prevDt = 0.0; self.have = False
    def step(self, req, dt, maxAccel=MAX_ACCEL):
        p = self.p
        maxRPM = MAX_SPEED * L2R
        if self.have:
            rate = (self.rpm - self.prev) / self.prevDt
            a = dt / (p["filt"] + dt)
            self.frate += a * (rate - self.frate)
        self.prev = self.rpm; self.prevDt = dt; self.have = True
        fr = min(max(abs(self.rpm) / maxRPM, 0.0), 1.0)
        fr = fr * fr * (3 - 2 * fr)
        tau = p["lowTau"] + fr * (p["highTau"] - p["lowTau"])
        lowA = min(p["lowAccel"], maxAccel) * L2R
        highA = min(p["highAccel"], maxAccel) * L2R
        lowB = min(p["lowAccel"], MAX_ACCEL) * L2R
        highB = min(p["highAccel"], MAX_ACCEL) * L2R
        drive = lowA + fr * (highA - lowA)
        brake = lowB + fr * (highB - lowB)
        up = brake if self.rpm < 0 else drive
        lo = -brake if self.rpm > 0 else -drive
        err = req - self.rpm
        reqA = err / tau + p["ki"] * self.integ - p["kd"] * self.frate
        bA = min(max(reqA, lo), up)
        js = p["jerk"] * dt
        self.acc += min(max(bA - self.acc, -js), js)
        udl = maxAccel * L2R; dbl = MAX_ACCEL * L2R
        self.acc = min(max(self.acc, -dbl if self.rpm > 0 else -udl), dbl if self.rpm < 0 else udl)
        self.rpm = min(max(self.rpm + self.acc * dt, -maxRPM), maxRPM)
        return self.rpm

def first(rows, i0, i1, cond):
    for i in range(i0, min(i1, len(rows))):
        if cond(rows[i]):
            return i
    return None

def med(xs):
    xs = sorted(x for x in xs if x is not None and not math.isnan(x))
    if not xs:
        return float("nan")
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])
