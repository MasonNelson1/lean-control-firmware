r"""Shared core of chair_status.py and chair_watch.py: read the tap log
(logs/live/current.csv) robustly and turn its lines into chair events.

  - tail(): seek straight to a time in the log (binary search on the laptop
    timestamps), so a multi-hour log costs only the part asked for.
  - split(): undo the Bluetooth link's damage. A lost newline runs two lines
    together ("...,DISARMDBG BOOT ..."): split them again and flag fragments
    that are not a whole line (clipped).
  - Tracker: a streaming state machine. Feed it lines in order; it keeps the
    chair's state (mode, wheel speed, bench step, firmware stamp, VESC faults,
    counters) and returns Event objects for anything worth knowing.

Parsing of the 20 Hz/1 Hz telemetry into tables stays chair_sql.py's job
(chair_status.py loads the window with chair_sql.load_lines). This module only
reads what the events need, key=value lines generically (kv()), so new fields
(DBG BTN, DBG IO gl=/pr=/bd=, DBG REGEN, DBG BATT) are picked up when present
and ignored when not.
"""

import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bench_report  # noqa: E402
import drive_log  # noqa: E402

LIVE = drive_log.LIVE
MODES = ("DISARM", "LEAN", "REMOTE", "ASSIST")
SIDE_OF_ID = drive_log.SIDE_OF_ID           # VESC CAN ids: left 2, right 26
ERPM_PER_RPM = drive_log.ERPM_PER_RPM       # 58.18 ERPM per wheel RPM
BUTTONS = ("lean", "remote", "disarm", "cal")
VBUS_LO, VBUS_HI = 48.0, 57.0               # pack voltage outside this: alert
FET_HOT_C = 70.0                            # VESC FET temp alert (VESC derates from 85 C)
VESC_STALE_MS = 200                         # STATUS_1 older than this: the bench and writes refuse
VESC_SILENT_MS = 1000                       # STATUS_1 older than this on 3 lines in a row: "not reporting"
POWER_ON_V, POWER_OFF_V = 40.0, 15.0        # bus above: battery on; every VESC below (~4.8 V standby): off
CTRL_STALL_MS = 20                          # control ticks are 5 ms apart; a gap over this is a stall
BOOT_GRACE_S = 15                           # VESC faults/voltages this soon after boot are power-up noise
REGEN_REMIND_S = 60                         # while the regen limit is below its baseline: say so again this often
REGEN_UNCONFIRMED_LINES = 3                 # DBG BATT ok=0 this many lines in a row (1 Hz): the VESCs don't hold the limit
# Why the regen limit in force is below the baseline (DBG BATT why=, src/regen_limit.h).
REGEN_WHY = {
    "trip": "suspected battery trip; stays until the setting is raised or a power cycle",
    "voltage": "pack near full; comes back by itself as it is used",
    "setting": "the setting was lowered by hand",
    "vesc-low": "a VESC held less mid-stop; back once the chair is not braking",
    "verify-failed": "a VESC did not take the limit; retried 3 times, 10 s apart",
    "no-readback": "a VESC did not answer the read-back; retried",
    "no-voltage": "no pack voltage yet; the VESCs keep what they hold",
}

# mc_fault_code (VESC firmware 6.06 datatypes.h)
FAULTS = ["NONE", "OVER_VOLTAGE", "UNDER_VOLTAGE", "DRV", "ABS_OVER_CURRENT", "OVER_TEMP_FET", "OVER_TEMP_MOTOR",
          "GATE_DRIVER_OVER_VOLTAGE", "GATE_DRIVER_UNDER_VOLTAGE", "MCU_UNDER_VOLTAGE", "BOOTING_FROM_WATCHDOG_RESET",
          "ENCODER_SPI", "ENCODER_SINCOS_BELOW_MIN_AMPLITUDE", "ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE",
          "FLASH_CORRUPTION", "HIGH_OFFSET_CURRENT_SENSOR_1", "HIGH_OFFSET_CURRENT_SENSOR_2",
          "HIGH_OFFSET_CURRENT_SENSOR_3", "UNBALANCED_CURRENTS", "BRK", "RESOLVER_LOT", "RESOLVER_DOS",
          "RESOLVER_LOS", "FLASH_CORRUPTION_APP_CFG", "FLASH_CORRUPTION_MC_CFG", "ENCODER_NO_MAGNET",
          "ENCODER_MAGNET_TOO_STRONG", "PHASE_FILTER"]

# Where a line can start. A match anywhere but position 0 means a lost newline.
SPLIT = re.compile(r"DBG |DYNAMIC_GAINS |Mode: |Setup successful|Empty plate|Knobs: ")
TEXT_STARTS = ("DBG ", "TAP ", "DYNAMIC_GAINS ", "Mode: ", "Setup successful", "Empty plate", "Knobs: ",
               "Calibration ", "Dynamic calibration", "Reach ", "Relaxed posture", "Seat empty", "Sensor reading",
               "Centre of pressure", "Profile ", "Soft stop", "Clearing soft", "Unknown mode")
# How each line kind ends when it arrived whole (the radio clips tails).
ENDS = {
    "R": re.compile(r"^DBG R \d+ -?\d+ -?\d+ -?\d+ -?\d+$"),
    "COP": re.compile(r"^DBG COP \d+( \S+){5}$"),
    "M": re.compile(r"^DBG M \d+( -?(?:[\d.]+|nan)){15}( -?(?:[\d.]+|nan)){0,2}$"),
    "VESC": re.compile(r" side=[LR]$"), "VVAL": re.compile(r" side=[LR]$"), "VFAULT": re.compile(r" side=[LR]$"),
    "SYS": re.compile(r" cfg=\d+$"),
    # Firmware from 2026-12-02 adds base= ... fndR= after trips=.
    "BATT": re.compile(r" trips=\d+( base=\S+ set=\S+ curve=\S+ vrest=\S+ ok=[01] why=\S+ wait=\S+ "
                       r"fndL=-?[\d.]+ fndR=-?[\d.]+)?$"),
    "SENSORS": re.compile(r" layout=(PLUS|CORNER)$"), "CORNER": re.compile(r" auto=\d$"),
    "BOOT": re.compile(r" up=\d+$"), "VESCPROBE": re.compile(r" replies=\d+$"),
    "IO": re.compile(r" seated=\d( glE=\d+/\d+/\d+ glL=\d+/\d+/\d+/\d+"
                     r"| gl=\S+ glMaxUs=\S+ pr=\S+ bn=\S+ bd=\S+ bl=\d+)?$"),
    "BTN": re.compile(r" vin=-?[\d.]+$"),
    "IMU": re.compile(r"^DBG IMU \d+ [LR]( -?\d+){8}$"), "IMUREF": re.compile(r" st=[onsxz]{2}$"),
}
VCONF = re.compile(r"^DBG VCONF id=\d+ cmd=\d+ len=(\d+) off=(\d+) ([0-9a-f]*)$")


# --------------------------------------------------------------------------- small helpers

def line_secs(line):
    """Seconds of the day from the tap's HH:MM:SS.fff prefix, or None."""
    try:
        return int(line[0:2]) * 3600 + int(line[3:5]) * 60 + float(line[6:12])
    except ValueError:
        return None


def clock(t):
    """Seconds (possibly past midnight) -> HH:MM:SS."""
    t = int(t) % 86400
    return f"{t // 3600:02d}:{t % 3600 // 60:02d}:{t % 60:02d}"


def kv(text):
    """key=value tokens of a line (first occurrence wins); bare words under '_words'."""
    out, words = {}, []
    for tok in text.split():
        k, eq, v = tok.partition("=")
        if eq:
            out.setdefault(k, v)
        else:
            words.append(tok)
    out["_words"] = words
    return out


def fnum(v):
    try:
        x = float(v)
    except (TypeError, ValueError):
        return None
    return x if math.isfinite(x) else None


def slash(v, n=None):
    """'1/2/3' -> [1.0, 2.0, 3.0] (None entries for junk); None if the count is wrong."""
    if v is None:
        return None
    parts = [fnum(p) for p in v.split("/")]
    return parts if n is None or len(parts) == n else None


def complete(seg):
    """True when a line looks whole: a 19-field telemetry row, or a DBG line
    ending the way its format ends. Unknown text lines pass if they start like a
    firmware or tap line."""
    if not seg:
        return False
    c = seg[0]
    if c.isdigit():
        f = seg.split(",")
        return len(f) == 19 and f[-1] in MODES and f[0].isdigit()
    if not seg.startswith(TEXT_STARTS):
        return False
    if seg.startswith("DBG "):
        kind = seg[4:seg.find(" ", 4)] if seg.find(" ", 4) > 0 else seg[4:]
        end = ENDS.get(kind)
        if end is not None:
            return end.search(seg) is not None
        if kind == "VCONF":
            m = VCONF.match(seg)
            return bool(m) and len(m[3]) == 2 * min(24, int(m[1]) - int(m[2]))
    return True


def split(text):
    """[(segment, whole?)] for one tap line: lines run together by a lost newline
    are split again; each piece says whether it is a whole line."""
    cuts = [m.start() for m in SPLIT.finditer(text) if m.start() > 0]
    if not cuts:
        return [(text, complete(text))]
    out, prev = [], 0
    for c in cuts + [len(text)]:
        piece = text[prev:c].strip()
        if piece:
            out.append((piece, complete(piece)))
        prev = c
    return out


# --------------------------------------------------------------------------- reading the file

def first_time(f):
    f.seek(0)
    f.readline()                          # header
    for _ in range(50):
        line = f.readline()
        if not line:
            return None
        t = line_secs(line.decode("utf-8", "replace"))
        if t is not None:
            return t
    return None


class Clock:
    """Seconds of the day -> seconds on one axis for the whole log (a log that
    runs past midnight keeps counting up)."""

    def __init__(self, first):
        self.first = first

    def __call__(self, t):
        if t is None or self.first is None:
            return t
        return t + 86400 if t < self.first - 3600 else t

    def parse(self, hhmmss):
        return self(drive_log.parse_clock(hhmmss))


def _time_at(f, pos, norm):
    f.seek(pos)
    if pos:
        f.readline()                      # partial line
    for _ in range(20):
        line = f.readline()
        if not line:
            return None
        t = line_secs(line.decode("utf-8", "replace"))
        if t is not None:
            return norm(t)
    return None


def offset_of(f, size, target, norm):
    """Byte offset of a line at or a little before `target` (binary search)."""
    lo, hi = 0, size
    while hi - lo > 1 << 16:
        mid = (lo + hi) // 2
        t = _time_at(f, mid, norm)
        if t is None or t >= target:
            hi = mid
        else:
            lo = mid
    return lo


def last_time(f, size, norm):
    back = min(size, 1 << 16)
    f.seek(size - back)
    for line in reversed(f.read(back).splitlines()):
        t = line_secs(line.decode("utf-8", "replace"))
        if t is not None:
            return norm(t)
    return None


def read_span(path, start=None, end=None, last=None, context=0.0):
    """Lines of the tap log in a time span, read by seeking (never the whole file).

    start/end are seconds on the log's axis (Clock); `last` = seconds before the
    end (the last line, or `end`). Returns dict: header, lines [(t, HH:MM:SS.fff, text)] from
    start - context on, the window start/end, the log's first time and Clock."""
    with open(path, "rb") as f:
        size = f.seek(0, 2)
        f.seek(0)
        header = f.readline().decode("utf-8", "replace").rstrip("\r\n")
        norm = Clock(first_time(f))
        t_last = last_time(f, size, norm)
        if end is None:
            end = t_last
        if start is None:
            start = (end if end is not None else 0) - (last if last is not None else 30)
        pos = offset_of(f, size, start - context, norm) if size else 0
        f.seek(pos)
        if pos:
            f.readline()
        data = f.read()
    lines = []
    for raw in data.decode("utf-8", "replace").splitlines():
        t = norm(line_secs(raw))
        if t is None or len(raw) < 13:
            continue
        if t < start - context:
            continue
        if end is not None and t > end:
            break
        lines.append((t, raw[:12], raw[13:]))
    return {"header": header, "lines": lines, "start": start, "end": end, "first": norm.first,
            "last_line": t_last, "clock": norm}


# --------------------------------------------------------------------------- events

class Event:
    """kind: what happened; t: seconds on the log axis; key: what to group it
    under (side, button line...); data: the numbers."""
    __slots__ = ("t", "kind", "key", "data")

    def __init__(self, t, kind, key=None, **data):
        self.t, self.kind, self.key, self.data = t, kind, key, data

    def __repr__(self):
        return f"Event({clock(self.t)} {self.kind} {self.key} {self.data})"


def fields_of(d):
    """kv() result as Event data (minus the bare words and names Event itself uses)."""
    return {k: v for k, v in d.items() if k not in ("_words", "t", "kind", "key")}


def power_up_fault(name, since_boot, vin):
    """A VESC fault that comes with powering up, not driving: on ~5 V standby (battery off;
    every boot today logged DRV at vin 4.8 V), or a supply fault in the first seconds."""
    if vin is not None and vin < POWER_OFF_V:
        return True
    return (since_boot is not None and since_boot < 5 and
            name in ("DRV", "UNDER_VOLTAGE", "BOOTING_FROM_WATCHDOG_RESET", "MCU_UNDER_VOLTAGE"))


def speed_band(rpm):
    if rpm is None:
        return "?"
    r = abs(rpm)
    return "0" if r < 1 else "1-10" if r < 10 else "10-30" if r < 30 else "30-60" if r < 60 else "60+"


def vwrite_fields():
    """{(kind, offset): Field} from vesc_set's layout, to name VWRITE changes. Lazy: vesc_set is optional."""
    try:
        import vesc_set
    except Exception:  # noqa: BLE001 - a missing dependency must not stop the monitor
        return {}
    return {(f.kind, f.off): f for f in vesc_set.LAYOUT.values()}


def describe_change(fields, kind, entry):
    """'17:0f>1f' -> 'can_status_msgs_r1 15→31' using the VESC config layout."""
    off, _, change = entry.partition(":")
    old, _, new = change.partition(">")
    try:
        f = fields.get(({"mc": "mcconf", "app": "appconf"}.get(kind, kind), int(off)))
    except ValueError:
        f = None
    if f is None or not new:
        return entry
    try:
        import vesc_set
        a, b = vesc_set.decode(f, bytes.fromhex(old)), vesc_set.decode(f, bytes.fromhex(new))
        return f"{f.name} {vesc_set.fmt(a)}→{vesc_set.fmt(b)}"
    except Exception:  # noqa: BLE001
        return f"{f.name} {old}→{new}"


class Tracker:
    """Feed tap-log lines in order (feed(t, text)); returns a list of Events per
    line and keeps the chair's state in attributes."""

    def __init__(self):
        self.t = None
        self.mode = None
        self.sel = None
        self.mode_pending = None          # (t, mode) from a "Mode:" line awaiting its DBG EVT
        self.row_mode = (None, 0)          # (mode, rows in a row) from telemetry rows
        self.last_mode_evt = -1e9
        self.rpm = (None, None)            # actual wheel RPM L/R (telemetry rows)
        self.cmd = (None, None)            # commanded (smoothed) RPM L/R
        self.cur = (None, None)            # VESC motor current L/R (DBG M)
        self.stamp = None
        self.up = None                     # firmware uptime (s) and the log time it was read at
        self.up_t = None
        self.booted_at = None
        self.bench = None                  # running bench: dict(begin, step, events, host)
        self.bench_last = None             # the last finished run
        self.fault = {"L": 0, "R": 0}
        self.sys = None                    # last DBG SYS key/values
        self.loops_ref = []                # recent loops/s, to spot a slowdown
        self.loop_slow = False
        self.io = None
        self.link_up = None
        self.vwrites = {}                  # tok -> dict(side, kind, op, changes, t)
        self.fields = None
        self.out_of_range = {}             # (source, side) -> samples in a row out of range (vbus events)
        self.power = None                  # main battery: True on, False off (VESCs on ~5 V standby), None unknown
        self.power_last = None             # the last state seen, kept across boots and link drops
        self.vin_last = {}                 # (source, side) -> (t, volts)
        self.off_since = None
        self.vesc_bad = {"L": 0, "R": 0}   # status lines in a row with STATUS_1 > VESC_SILENT_MS
        self.vesc_silent = {"L": None, "R": None}  # time it went silent
        self.stamp_seen = False            # a DBG BOOT line since the last boot
        self.link_up_t = None
        self.up_candidate = None           # (t, uptime) that looked like a restart, awaiting a second reading
        self.link_dropped = False          # a TAP link down since the last uptime reading
        self.regen = None                  # last DBG BATT with base=: dict(lim, base, why, below, since, said)
        self.regen_bad = 0                 # DBG BATT lines in a row with ok=0
        self.stats = {"lines": 0, "clipped": 0, "rows": 0, "tap": 0}

    # -- helpers
    def _bench_step(self):
        return self.bench["step"] if self.bench else None

    def _ctx(self):
        rl, rr = self.rpm
        cl, cr = self.cur
        rpm = max(abs(rl or 0), abs(rr or 0)) if rl is not None or rr is not None else None
        cur = max(abs(cl or 0), abs(cr or 0)) if cl is not None or cr is not None else None
        return {"rpm": rpm, "cur": cur, "step": self._bench_step(), "mode": self.mode}

    def _boot(self, t, why):
        self.booted_at = t
        self.fault = {"L": 0, "R": 0}
        self.sys, self.io, self.loops_ref, self.loop_slow = None, None, [], False
        self.stamp_seen = False
        self.vesc_bad = {"L": 0, "R": 0}
        self.power, self.vin_last, self.off_since = None, {}, None   # re-learn the battery state
        self.regen, self.regen_bad = None, 0                         # the limit starts over at power-on
        ev = [Event(t, "boot", None, why=why, mode=self.mode, at=self.t)]
        if why.startswith("uptime"):
            self.mode, self.row_mode = None, (None, 0)               # re-learn it from the rows
        if self.bench:
            ev.append(self._bench_end(t, "reboot"))
        return ev

    def _uptime(self, t, up):
        """Note a firmware uptime; [boot events] when it shows the Teensy restarted. The
        uptime falling behind the laptop clock by > 5 s means a restart, even when the link
        was down across it (no "Setup successful" line) and the uptime is no lower than before."""
        out = []
        if self.up is not None and self.up_t is not None:
            lag = (t - self.up_t) - (up - self.up)
            if lag > 5 and (self.booted_at is None or t - self.booted_at > up + 5):
                # A clipped line can look whole ("DBG BOOT ... up=1" from "up=120"): believe a
                # restart only when the next reading agrees with this one.
                cand = self.up_candidate
                if cand is None or abs((t - cand[0]) - (up - cand[1])) > 3:
                    self.up_candidate = (t, up)
                    return out
                self.up_candidate = None
                why = "uptime reset" + (" (restart while the link was down)" if self.link_dropped else
                                        " (restart; its boot lines were lost)")
                out = self._boot(cand[0] - cand[1], why)
            elif self.up_candidate is not None:
                self.up_candidate = None          # the odd reading was a clipped line
        self.up, self.up_t = up, t
        self.link_dropped = False
        return out

    def since_boot(self, t):
        return None if self.booted_at is None else t - self.booted_at

    # -- main entry
    def feed(self, t, text):
        """One tap line (without the HH:MM:SS, prefix). Returns [Event]."""
        out = []
        if self.t is not None and t - self.t > 2.0 and not text.startswith("TAP "):
            sb = self.since_boot(t)
            settling = (sb is not None and sb < BOOT_GRACE_S) or (
                self.link_up_t is not None and t - self.link_up_t < 10)
            out.append(Event(self.t, "gap", None, secs=t - self.t, boot=settling))
        self.t = t
        if self.mode_pending and t - self.mode_pending[0] > 0.5:
            pt, pm = self.mode_pending
            self.mode_pending = None
            if pm != self.mode:
                out.append(Event(pt, "mode", None, frm=self.mode, to=pm, why="?", sel=None))
                self.mode = pm
                self.last_mode_evt = pt
        if text.startswith("TAP "):
            self.stats["tap"] += 1
            out += self._tap(t, text)
            return out
        for seg, whole in split(text):
            self.stats["lines"] += 1
            if not whole:
                self.stats["clipped"] += 1
                # A glitch line that lost its head ("...53.VT 101284 btn-glitch src=cal kind=low") still counts.
                g = seg.find("btn-glitch src=")
                if g > 0 and not seg.startswith("DBG EVT"):
                    seg = "DBG EVT 0 " + seg[g:]
            try:
                out += self._line(t, seg, whole)
            except (ValueError, IndexError, KeyError, TypeError):
                pass  # a garbled line never stops the tracker
        return out

    def _tap(self, t, text):
        if text.startswith("TAP link down"):
            self.link_up = False
            self.link_dropped = True
            self.power, self.vin_last, self.off_since = None, {}, None  # unknown until the chair talks again
            why = text[text.find("(") + 1:text.rfind(")")] if "(" in text else ""
            return [Event(t, "link-down", None, why=why)]
        if text.startswith("TAP link up"):
            self.link_up = True
            self.link_up_t = t
            return [Event(t, "link-up", None)]
        return []

    def _line(self, t, s, whole):
        c = s[0]
        if c.isdigit():
            return self._row(t, s) if whole else []
        if not s.startswith("DBG "):
            return self._text(t, s)
        kind = s[4:s.find(" ", 4)] if s.find(" ", 4) > 0 else s[4:]
        handler = getattr(self, "_dbg_" + kind, None)
        return handler(t, s, whole) if handler else []

    def _row(self, t, s):
        f = s.split(",")
        self.stats["rows"] += 1
        self.rpm = (fnum(f[14]), fnum(f[15]))
        self.cmd = (fnum(f[11]), fnum(f[12]))
        mode = f[18]
        pm, n = self.row_mode
        self.row_mode = (mode, n + 1 if mode == pm else 1)
        # A mode change whose DBG EVT and "Mode:" lines were both lost.
        if (self.mode is not None and mode != self.mode and self.row_mode[1] >= 3 and self.mode_pending is None
                and t - self.last_mode_evt > 1.0):
            ev = Event(t, "mode", None, frm=self.mode, to=mode, why="line lost; seen in telemetry", sel=None)
            self.mode = mode
            self.last_mode_evt = t
            return [ev]
        if self.mode is None:
            self.mode = mode
        return []

    def _text(self, t, s):
        if s.startswith("Mode: "):
            m = s[6:].strip()
            if m in MODES:
                if self.mode is None:
                    self.mode = m
                elif m != self.mode:
                    self.mode_pending = (t, m)
            return []
        if s.startswith("Setup successful"):
            if self.mode_pending:
                self.mode = self.mode_pending[1]
                self.mode_pending = None
            return self._boot(t, "setup")
        return []

    # -- DBG kinds
    def _dbg_M(self, t, s, whole):
        p = s.split()
        if len(p) < 6:
            return []
        self.cur = (fnum(p[3]), fnum(p[4]))
        out = []
        if whole and len(p) >= 20:
            for side, v in (("L", fnum(p[18])), ("R", fnum(p[19]))):
                out += self._vbus(t, "M", side, v)
        return out

    def _vbus(self, t, src, side, v):
        """Bus voltage sample: power on/off events, and a vbus event when it leaves 48-57 V
        with the battery on (over: at once; under: held for 1 s (DBG M) or 2 lines (DBG VESC),
        so the ramp when the battery is switched off doesn't count)."""
        if v is None or v <= 0.5:
            return []
        out = self._power(t, src, side, v)
        key = (src, side)
        n = self.out_of_range.get(key, 0)
        high, low = v > VBUS_HI, POWER_OFF_V <= v < VBUS_LO
        n = n + 1 if (high or low) else 0
        self.out_of_range[key] = n
        need = 1 if high else 20 if src == "M" else 2
        if n == need and self.power is not False:
            sb = self.since_boot(t)
            out.append(Event(t, "vbus", side, v=v, src=src, boot=sb is not None and sb < BOOT_GRACE_S))
        return out

    def _power(self, t, src, side, v):
        self.vin_last[(src, side)] = (t, v)
        recent = [vv for tt, vv in self.vin_last.values() if t - tt <= 3.0]
        if any(vv >= POWER_ON_V for vv in recent):
            state = True
        elif recent and all(vv < POWER_OFF_V for vv in recent):
            state = False
        else:
            return []
        if state:
            self.off_since = None
        if state == self.power:
            return []
        if not state:
            if self.off_since is None:
                self.off_since = t
            if t - self.off_since < 2.0:
                return []
        prev, self.power, self.power_last = self.power_last, state, state
        self.off_since = None
        return [Event(t, "power", None, on=state, v=max(recent), prev=prev,
                      changed=prev != state and not (prev is None and state))]

    def _dbg_EVT(self, t, s, whole):
        p = s.split(" ", 4)
        if len(p) < 4:
            return []
        kind = p[3]
        rest = p[4] if len(p) > 4 else ""
        d = kv(rest)
        w = d["_words"]
        if kind == "btn-glitch":
            line = d.get("src", "?")
            if line not in BUTTONS:
                line = next((b for b in BUTTONS if b.startswith(line)), None) if line != "?" else None
                if line is None:
                    return []
            return [Event(t, "glitch", line, how=d.get("kind"), us=None, **self._ctx())]
        if kind == "btn":
            if len(w) >= 2 and w[1] == "down":
                return [Event(t, "press", w[0], **self._ctx())]
            return []
        if kind == "mode":
            to = w[0] if w else None
            if to not in MODES:
                return []
            self.mode_pending = None
            frm = self.mode
            self.mode, self.sel, self.last_mode_evt = to, d.get("sel"), t
            if frm == to:
                return []
            return [Event(t, "mode", None, frm=frm, to=to, why=d.get("why", "?"), sel=d.get("sel"))]
        if kind == "select":
            return []
        if kind == "brake-latch":
            return [Event(t, "brake", None, on=bool(w) and w[0] == "on", why=d.get("why", "?"))]
        if kind in ("rail-disarm", "cop-jump"):
            return [Event(t, "sensor-disarm", kind, raw=d.get("raw"))]
        if kind == "cop-jump-live":
            # A CoP jump with every channel live (firmware 2026-12-01+): logged, no disarm, no brake.
            # Suspect the plate (rocking on a diagonal) before the software.
            return [Event(t, "cop-jump-live", None, raw=d.get("raw"))]
        if kind == "would-disarm":
            # Testing builds: a disarm that only logged (≤ 1/s per why). why=rail|cop-jump carry raw=
            # (SENSOR_FAULTS_LOG_ONLY), why=seat-empty carries mode=, why=flip (FLIP_STOP_ENABLED false)
            # carries tilt= rate= src= trig= tL= tR= rL= rR= mode=.
            # why=flip (the log-only flip detector) carries the angles and rates that triggered it.
            raw, mode = d.get("raw"), d.get("mode")
            detail = " ".join(f"{k}={v}" for k, v in d.items() if k not in ("_words", "why"))
            return [Event(t, "would-disarm", d.get("why", "?"), raw=raw, mode=mode, detail=detail)]
        if kind in ("regen-trip", "regen-reset", "regen-limit", "regen-correct"):
            # regen-limit: the limit in force changed (lim= was= base= why=). regen-correct: a VESC
            # found holding something else was brought to the limit (id= found= to=).
            return [Event(t, kind, None, **fields_of(d))]
        # Flip detector (src/flip_detect.h). The chair runs it LOG ONLY (FLIP_STOP_ENABLED false):
        # a detected flip arrives as "would-disarm why=flip ..." and is handled with the other
        # would-disarm lines above. "flip", "flip-clear" and "flip-blocked" only come from a
        # build with the stop switched on.
        if kind == "flip":
            return [Event(t, "flip", d.get("src", "?"), tilt=fnum(d.get("tilt")), rate=fnum(d.get("rate")),
                          trig=d.get("trig", "?"), tL=fnum(d.get("tL")), tR=fnum(d.get("tR")), mode=d.get("mode"))]
        if kind in ("flip-clear", "flip-blocked", "imu-disagree"):
            return [Event(t, kind, None, **fields_of(d))]
        if kind == "imu-state":
            # imu-state <L|R> <old>><new>: o usable, n no level, s stale, x AHRS suspect, z IMU switched off
            frm, _, to = (w[1] if len(w) > 1 else "?>?").partition(">")
            return [Event(t, "imu-state", w[0] if w else "?", frm=frm, to=to)]
        if kind == "imu-level":
            return [Event(t, "imu-level", w[0] if w else "?", **fields_of(d))]
        if kind == "stop-guard":
            return [Event(t, "stop-guard", w[0] if w else "?", on=len(w) > 1 and w[1] == "on",
                          meas=fnum(d.get("meas")), cmd=fnum(d.get("cmd")))]
        if kind in ("settings", "settings-saved", "profile"):
            return [Event(t, "settings", kind, detail=rest.strip())]
        if kind.startswith("cal"):
            return [Event(t, "cal", kind, detail=rest.strip())]
        return []

    def _dbg_BTN(self, t, s, whole):
        # DBG BTN <ms> src=<line> us=<µs> q=<0|1> k=<p|b|g> mode= imL= imR= iinL= iinR= rpmL= rpmR= vin=
        d = kv(s)
        line, k = d.get("src"), d.get("k")
        if line not in BUTTONS:
            return []                       # the line name was clipped away
        ctx = self._ctx()
        if whole:                           # a clipped line's context numbers can be anything ("imL=776 1.31 ...")
            rl, rr = fnum(d.get("rpmL")), fnum(d.get("rpmR"))
            il, ir = fnum(d.get("imL")), fnum(d.get("imR"))
            if rl is not None or rr is not None:
                ctx["rpm"] = max(abs(rl or 0), abs(rr or 0))
            if il is not None or ir is not None:
                ctx["cur"] = max(abs(il or 0), abs(ir or 0))
            if d.get("mode") in MODES:
                ctx["mode"] = d["mode"]
        us = fnum(d.get("us"))
        if k == "g":
            return [Event(t, "glitch", line, how="pulse", us=us, **ctx)]
        if k == "p" or d.get("q") == "1":
            return [Event(t, "press", line, us=us, **ctx)]
        if k == "b":
            return [Event(t, "bounce", line, us=us, **ctx)]
        return []

    def _dbg_VFAULT(self, t, s, whole):
        d = kv(s)
        side = d.get("side") or SIDE_OF_ID.get(int(fnum(d.get("id")) or -1), "?")
        code = int(fnum(d.get("code")) or 0)
        name = d.get("name") or (FAULTS[code] if code < len(FAULTS) else f"code {code}")
        if name == "NONE" or code == 0:
            self.fault[side] = 0
            return [Event(t, "fault-clear", side)]
        self.fault[side] = code
        sb = self.since_boot(t)
        vin = fnum(d.get("vin"))
        return [Event(t, "fault", side, name=name, code=code, vin=vin, imot=fnum(d.get("imot")),
                      erpm=fnum(d.get("erpm")), src="VFAULT", standby=vin is not None and vin < POWER_OFF_V,
                      boot=power_up_fault(name, sb, vin))]

    def _dbg_VVAL(self, t, s, whole):
        d = kv(s)
        side = d.get("side")
        code = fnum(d.get("fault"))
        if side not in ("L", "R") or code is None:
            return []
        code = int(code)
        if code == 0:
            self.fault[side] = 0
            return []
        if self.fault.get(side) == code:
            return []
        self.fault[side] = code  # a fault whose DBG VFAULT line was lost
        sb = self.since_boot(t)
        vin = fnum(d.get("vin"))
        standby = vin is not None and vin < POWER_OFF_V
        return [Event(t, "fault", side, name=FAULTS[code] if code < len(FAULTS) else f"code {code}", code=code,
                      vin=vin, imot=fnum(d.get("imot")), erpm=fnum(d.get("erpm")), src="VVAL", standby=standby,
                      boot=power_up_fault(FAULTS[code] if code < len(FAULTS) else "", sb, vin))]

    def _dbg_VESC(self, t, s, whole):
        d = kv(s)
        side = d.get("side")
        if side not in ("L", "R"):
            return []
        out = []
        age = fnum(d.get("age"))
        ages = slash(d.get("ages"))
        s1 = ages[0] if ages else age
        if s1 is not None and s1 >= 0 and whole:
            out += self._vbus(t, "VESC", side, fnum(d.get("vin")))
        sb = self.since_boot(t)
        boot = sb is not None and sb < BOOT_GRACE_S
        if s1 is not None and self.power is not False:
            silent = s1 < 0 or s1 > VESC_SILENT_MS
            self.vesc_bad[side] = self.vesc_bad[side] + 1 if silent else 0
            other = self.vin_last.get(("VESC", "R" if side == "L" else "L"))
            bus_up = any(v >= POWER_ON_V and t - tt < 1.0 for (src, _), (tt, v) in self.vin_last.items() if src == "M")                 or (other is not None and other[1] >= POWER_ON_V and t - other[0] < 2.5)
            if (silent and self.vesc_bad[side] >= 3 and self.vesc_silent[side] is None and not boot
                    and self.power is True and bus_up):
                self.vesc_silent[side] = t
                out.append(Event(t, "vesc-silent", side, age=s1))
            elif not silent and self.vesc_silent[side] is not None:
                out.append(Event(t, "vesc-back", side, secs=t - self.vesc_silent[side]))
                self.vesc_silent[side] = None
            if VESC_STALE_MS < s1 <= VESC_SILENT_MS or (silent and self.vesc_bad[side] == 1):
                out.append(Event(t, "stale-vesc", side, age=s1, boot=boot))
        elif self.power is False:
            self.vesc_bad[side] = 0
            self.vesc_silent[side] = None
        fet = fnum(d.get("fetC"))
        if fet is not None and fet >= FET_HOT_C:
            out.append(Event(t, "hot", side, fetC=fet))
        return out

    def _dbg_SYS(self, t, s, whole):
        d = kv(s)
        out = []
        prev = self.sys
        up = fnum(d.get("up"))
        if up is not None:
            b = self._uptime(t, up)
            if b:
                out += b
                prev = None
            elif self.up_candidate is not None:
                return out        # maybe a restart (confirmed by the next reading): its counters started over
        if prev:
            def delta(key, i=None, n=None):
                a, b = d.get(key), prev.get(key)
                if i is not None:
                    a, b = slash(a, n), slash(b, n)
                    a, b = (a[i] if a else None), (b[i] if b else None)
                else:
                    a, b = fnum(a), fnum(b)
                return None if a is None or b is None else a - b
            dtx = delta("canTxFail")
            if dtx and dtx > 0:
                out.append(Event(t, "can-txfail", None, n=dtx, total=fnum(d.get("canTxFail")), up=up))
            dl = delta("drop", 1, 2)
            if dl and dl > 0:
                out.append(Event(t, "bt-drop", None, n=dl))
        for k in ("tec", "rec"):
            v = fnum(d.get(k))
            if v and v > 0 and self.power is not False and (prev is None or fnum(prev.get(k)) != v):
                out.append(Event(t, "can-err", k, n=v))
        ctrl = slash(d.get("ctrl"), 2)
        if whole and ctrl and ctrl[1] is not None and ctrl[1] > CTRL_STALL_MS and (up or 0) > 30:
            out.append(Event(t, "ctrl-stall", None, ms=ctrl[1], loopMax=fnum(d.get("loopMax"))))
        loops = fnum(d.get("loops"))
        if loops is not None and whole:
            ref = sorted(self.loops_ref)[len(self.loops_ref) // 2] if len(self.loops_ref) >= 5 else None
            if ref and loops < 0.5 * ref and not self.loop_slow:
                self.loop_slow = True
                out.append(Event(t, "loop-slow", None, loops=loops, ref=ref, loopMax=fnum(d.get("loopMax"))))
            elif ref and loops > 0.8 * ref and self.loop_slow:
                self.loop_slow = False
            if not self.loop_slow:
                self.loops_ref = (self.loops_ref + [loops])[-20:]
        if whole or prev is None:
            self.sys = d
        return out

    def _dbg_IO(self, t, s, whole):
        if whole:
            self.io = kv(s)
        return []

    def _dbg_BOOT(self, t, s, whole):
        d = kv(s)
        stamp, up = d.get("stamp"), fnum(d.get("up"))
        out = []
        if up is not None:
            out += self._uptime(t, up)
        if stamp and re.fullmatch(r"[0-9a-f]{8}", stamp):
            if stamp != self.stamp or not self.stamp_seen:
                out.append(Event(t, "stamp", None, stamp=stamp, was=self.stamp, new=d.get("new") == "1", up=up,
                                 first=not self.stamp_seen))
            self.stamp, self.stamp_seen = stamp, True
        return out

    def _dbg_REGEN(self, t, s, whole):
        d = kv(s)
        w = d["_words"][2:]                # DBG REGEN <what> ... (no ms)
        fields = fields_of(d)
        if "refused" in w:
            return [Event(t, "regen-refused", None, **fields)]
        if "setting" in d and "was" in d:   # DBG REGEN setting=<A> was=<A>: the ceiling was changed by hand
            return [Event(t, "regen-setting", None, **fields)]
        if "giving-up" in w:
            return [Event(t, "regen-giveup", None, **fields)]
        if "set" in d and "ok" in d:
            if d.get("ok") == "0":
                return [Event(t, "regen-mismatch", None, **fields)]
            return [Event(t, "regen-set", None, **fields)]
        return []

    def _dbg_BATT(self, t, s, whole):
        """The regen limit against its baseline, from the 1 Hz line itself (an event line can be
        lost on the radio; this one comes again every second). regen-state events: the limit went
        below the baseline or its reason changed (below=True), is still below (still=True, every
        REGEN_REMIND_S), or is back (below=False). regen-unconfirmed: the VESCs have not read back
        the limit for REGEN_UNCONFIRMED_LINES lines."""
        if not whole:
            return []
        d = kv(s)
        lim, base = fnum(d.get("lim")), fnum(d.get("base"))
        if lim is None or base is None:
            return []                       # firmware before 2026-12-02: no baseline to compare with
        out = []
        why = d.get("why", "?")
        below = lim < base - 0.05
        prev = self.regen
        info = {"lim": lim, "base": base, "why": why, "wait": d.get("wait", "-"), "set": fnum(d.get("set")),
                "curve": fnum(d.get("curve")), "vrest": fnum(d.get("vrest"))}
        if below:
            changed = prev is None or not prev["below"] or prev["why"] != why or abs(prev["lim"] - lim) > 0.05
            since = t if prev is None or not prev["below"] else prev["since"]
            said = prev["said"] if prev and prev["below"] else t
            if changed:
                out.append(Event(t, "regen-state", None, below=True, still=False, secs=t - since, **info))
                said = t
            elif t - said >= REGEN_REMIND_S:
                out.append(Event(t, "regen-state", None, below=True, still=True, secs=t - since, **info))
                said = t
            self.regen = dict(info, below=True, since=since, said=said)
        else:
            if prev is not None and prev["below"]:
                out.append(Event(t, "regen-state", None, below=False, still=False, secs=t - prev["since"],
                                 was=prev["lim"], was_why=prev["why"], **info))
            self.regen = dict(info, below=False, since=t, said=t)
        ok = d.get("ok")
        self.regen_bad = self.regen_bad + 1 if ok == "0" and why != "no-voltage" else 0
        if self.regen_bad == REGEN_UNCONFIRMED_LINES:
            out.append(Event(t, "regen-unconfirmed", None, rbL=fnum(d.get("rbL")), rbR=fnum(d.get("rbR")), **info))
        return out

    def _dbg_VWRITE(self, t, s, whole):
        # DBG VWRITE <ms> tok=<n> L|R mc|app start|read id= n= <off>:<old>><new>,...
        # DBG VWRITE <ms> tok=<n> cas-ok|send|acked|stale|retry|verify-diff|done result= why=
        # DBG VWRITE <ms> L|R mc|app refused why=
        d = kv(s)
        w = d["_words"][3:]
        tok = d.get("tok")
        if "refused" in w:
            side = w[0] if w and w[0] in ("L", "R") else "?"
            return [Event(t, "vwrite-refused", side, cfg=w[1] if len(w) > 1 else "?", why=d.get("why", "?"))]
        if len(w) >= 3 and w[0] in ("L", "R") and w[2] in ("start", "read"):
            changes = []
            if w[2] == "start" and len(w) >= 4:
                if self.fields is None:
                    self.fields = vwrite_fields()
                changes = [describe_change(self.fields, w[1], e) for e in w[3].split(",") if e]
            self.vwrites[tok] = {"side": w[0], "kind": w[1], "op": w[2], "changes": changes, "t": t}
            return []
        if w and w[0] == "done":
            job = self.vwrites.pop(tok, None) or {"side": "?", "kind": "?", "op": "?", "changes": [], "t": t}
            why = s.split("why=", 1)[1] if "why=" in s else ""
            result = d.get("result", "?")
            kind = "vread" if job["op"] == "read" or why == "read" else "vwrite"
            return [Event(t, kind, job["side"], cfg=job["kind"], result=result, why=why, changes=job["changes"],
                          ok=result == "ok")]
        return []

    def _dbg_BENCH(self, t, s, whole):
        m = bench_report.BENCH.match(s)
        if not m:
            return []
        ms = int(m[1])
        d = bench_report.kv(m[2])
        what = d.get("what")
        host = clock(t)
        if what == "refused":
            return [Event(t, "bench-refused", None, why=d.get("why", "?"))]
        if what == "begin":
            out = []
            if self.bench:
                out.append(self._bench_end(t, "superseded"))
            self.bench = {"begin": t, "step": None, "events": [("bench", ms, host, d)], "host": host,
                          "steps": d.get("steps")}
            out.append(Event(t, "bench-begin", None, steps=d.get("steps")))
            return out
        if not self.bench:
            return []
        self.bench["events"].append(("bench", ms, host, d))
        if "step" in d and d.get("what") == "start":
            self.bench["step"] = d["step"]
        if what in ("done", "released"):
            return [self._bench_end(t, what)]
        return []

    def _bench_end(self, t, how):
        run = self.bench
        self.bench = None
        runs = bench_report.split_runs(run["events"])
        r = runs[-1] if runs else {"refused": None, "done": None, "abort": None, "steps": []}
        if r.get("steps") is None:
            bench_report.summarize_run(r)
        outcome = bench_report.outcome(r) if how in ("done", "released") else f"ended by {how}"
        rel = next((e[3] for e in reversed(run["events"]) if e[3].get("what") == "released"), None)
        if how == "released" and not r.get("abort") and not r.get("done") and rel:
            # The abort line was lost on the radio; the release line still says why.
            r["abort"] = {"why": rel.get("why", "?"), "step": self.bench.get("step") if self.bench else run["step"]}
            outcome = f"ABORTED why={rel.get('why', '?')} at step {run['step']} (abort line lost)"
        notes = bench_report.interpretation(r) if r.get("steps") else []
        flagged = [x.get("step") for x in r.get("steps", [])
                   if [f for f in bench_report.flags_for(x) if "expected" not in f]]
        self.bench_last = {"begin": run["begin"], "end": t, "outcome": outcome, "notes": notes,
                           "flagged": flagged, "run": r, "how": how}
        return Event(t, "bench-end", None, outcome=outcome, notes=notes, flagged=flagged, begin=run["begin"],
                     abort=(r.get("abort") or {}).get("why"))


POWER_NOISE = ("vbus", "stale-vesc", "vesc-silent", "gap")


def drop_power_down_noise(events, before=5.0):
    """Events minus what switching the battery off causes in the seconds before the
    tracker calls it off (the bus ramping down through 48 V, the VESCs going quiet).
    An e-stop also takes the link down before "off" can be seen: a link drop counts too
    (the tap notices 5 s after the last line)."""
    offs = [e.t for e in events if e.kind == "power" and not e.data["on"]]
    offs += [e.t - 5.0 for e in events if e.kind == "link-down"]
    if not offs:
        return events
    return [e for e in events if not (power_noise(e) and any(0 <= o - e.t <= before for o in offs))]


def power_noise(e):
    """An event that powering down produces (an over-voltage spike is never that)."""
    return e.kind in POWER_NOISE and not (e.kind == "vbus" and e.data.get("v", 0) > VBUS_HI)


def headline(bench_last):
    """bench_report's verdict in one line: outcome, then the current-asymmetry note and flagged steps."""
    if not bench_last:
        return ""
    parts = [bench_last["outcome"]]
    for n in bench_last["notes"]:
        m = re.match(r"Steady holds: the (left|right) side draws (\d+)% more current on average \((.*)\)", n)
        if m:
            verdict = "check binding" if m[3].startswith("check") else "normal spread"
            parts.append(f"{m[1][0].upper()} +{m[2]}% current at steady speed ({verdict})")
        elif n.startswith("Steady holds"):
            parts.append(n.rstrip("."))
    fl = bench_last["flagged"]
    if fl:
        parts.append(f"flagged {len(fl)}: " + ",".join(fl[:4]) + ("…" if len(fl) > 4 else ""))
    elif bench_last["run"].get("steps"):
        parts.append("no step flagged")
    return "; ".join(parts)
