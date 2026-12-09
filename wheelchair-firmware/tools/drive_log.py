r"""Shared loader for brake_report.py and lowspeed_report.py.

Parsing is chair_sql.load()'s job; this module only lines its tables up on one
clock and converts units:
  - 20 Hz samples (telemetry row + the `DBG M` line of the same control tick,
    matched on the firmware's time_ms) on the firmware clock, mapped to log
    seconds per boot (the Teensy's millis() restarts on every power-up);
  - bus voltage samples from every source in the log (DBG VESC, DBG VVAL,
    DBG VFAULT, and DBG BAT / DBG BATT when the firmware sends them);
  - VESC faults, DBG EVT events, tap link / boot lines;
  - the battery regen limit in force (DBG BATT lim, DBG REGEN set, or the
    VESC's own l_in_current_min decoded from the DBG VCONF dumps).

Drivetrain constants are the firmware's own (src/drive_constants.h,
src/vesc_can.h), not the nominal ones.
"""

import bisect
import functools
import gzip
import json
import math
import os
import re
import struct
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import chair_sql  # noqa: E402
import vesc_conf  # noqa: E402

LIVE = os.path.normpath(chair_sql.LIVE)
EXPERIMENTS = os.path.normpath(os.path.join(HERE, "..", "..", "experiments"))

# 74.75" measured rolling circumference (DriveConstants::WHEEL_CIRCUMFERENCE_M,
# 1.899 m). A nominal 24" (0.61 m) wheel would be 1.916 m, 0.9% more. The chair
# can override it live (setting "Wheel circumference"); pass --circ to match.
CIRC_M = 74.75 * 0.0254
# Firmware VESC_ERPM_PER_WHEEL_RPM: 14.5454:1 overall x 4 pole pairs. The CSV's
# *ActualRPM columns are the VESC's ERPM divided by this.
ERPM_PER_RPM = 14.5454 * 4.0
MIN_ERPM = 300                          # VESC s_pid_min_erpm on the chair
DEADBAND_RPM = MIN_ERPM / ERPM_PER_RPM  # 5.16 wheel RPM: below this the VESC's speed PID lets go
SIDE_OF_ID = {2: "L", 26: "R"}          # VESC CAN ids (left=2, right=26, set on the real chair)
VIN_VALID = 40.0
OVER_VOLTAGE = 1
UNDER_VOLTAGE = 2

MODE = re.compile(r"^[A-Z][A-Z_]{1,11}$")
VCONF = re.compile(r"DBG VCONF id=(\d+) cmd=(\d+) len=(\d+) off=(\d+) ([0-9a-f]+)")


def wall(secs):
    """Seconds of the day -> HH:MM:SS.s"""
    secs %= 86400
    return f"{int(secs // 3600):02d}:{int(secs % 3600 // 60):02d}:{secs % 60:04.1f}"


def parse_clock(text):
    parts = [float(p) for p in text.split(":")]
    while len(parts) < 3:
        parts.append(0.0)
    return parts[0] * 3600 + parts[1] * 60 + parts[2]


def fnum(v):
    """A finite float, or None (NULL, text left by a garbled line, nan)."""
    if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
        return float(v)
    return None


def kv_tokens(text):
    out = {}
    for tok in text.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def kv_float(d, key):
    try:
        v = float(d[key])
    except (KeyError, ValueError):
        return None
    return v if math.isfinite(v) else None


# --------------------------------------------------------------------------- file prep

def _read_lines(path):
    if path.lower().endswith(".bin"):  # an SD card log (tools/sd_decode.py), as tap lines
        import sd_decode
        return [line + "\n" for line in sd_decode.tap_lines(sd_decode.read(path), os.path.basename(path))]
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rt", encoding="utf-8", errors="replace", newline="") as f:
        return f.read().splitlines(keepends=True)


def _line_secs(line):
    """HH:MM:SS.fff at the start of a tap line (fast: strptime on 400k lines takes seconds)."""
    try:
        h, m, s = line[:line.index(",")].split(":")
        return int(h) * 3600 + int(m) * 60 + float(s)
    except ValueError:
        return None


def prepare(path, since=None, last=None):
    """A plain CSV chair_sql.load() can read: gunzipped and cut to --since/--last
    (whole lines dropped before the cut, nothing re-parsed). Returns (path, temp?)."""
    if not path.lower().endswith((".gz", ".bin")) and since is None and last is None:
        return path, False
    lines = _read_lines(path)
    if since is not None or last is not None:
        times, day, prev = [], 0.0, None
        for line in lines[1:]:
            t = _line_secs(line)
            if t is not None:
                if prev is not None and t < prev - 43200:
                    day += 86400          # crossed midnight
                prev = t
                t += day
            times.append(t)
        valid = [t for t in times if t is not None]
        if valid:
            cut = -math.inf
            if since is not None:
                cut = parse_clock(since)
                while cut < valid[0] - 43200:
                    cut += 86400
            if last is not None:
                cut = max(cut, valid[-1] - last * 60)
            first = next((i for i, t in enumerate(times) if t is not None and t >= cut), len(times))
            lines = lines[:1] + lines[1 + first:]
    fd, tmp = tempfile.mkstemp(suffix=".csv", prefix="drive_log_")
    with os.fdopen(fd, "w", encoding="utf-8", newline="") as f:
        f.writelines(lines)
    return tmp, True


# --------------------------------------------------------------------------- the log

class Sample:
    """One 20 Hz control tick. RPM fields are wheel RPM; cur/iin in A (None without DBG M)."""
    __slots__ = ("T", "s", "ms", "seg", "mode", "tgtL", "tgtR", "cmdL", "cmdR", "actL", "actR",
                 "curL", "curR", "iinL", "iinR", "dutyL", "dutyR")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))


class Log:
    def __init__(self, path, since=None, last=None, circ=CIRC_M):
        self.path = path
        self.circ = circ
        plain, temp = prepare(path, since, last)
        try:
            with open(plain, encoding="utf-8", errors="replace") as f:
                f.readline()
                first = f.readline()
            self.wall0 = _line_secs(first) if first else 0.0
            self.db = chair_sql.load(plain)
        finally:
            if temp:
                os.remove(plain)
        self._samples()
        self._motor()
        self._voltage()
        self._events()
        self._limits()

    def __del__(self):
        db = getattr(self, "db", None)
        if db is not None:
            db.close()

    # ---- time
    def wall(self, T):
        return wall(self.wall0 + T)

    def ms_to_T(self, ms, s):
        """Firmware millis() on the line logged at log-second s -> log seconds on the
        sample clock (None when ms doesn't fit any boot: a garbled number)."""
        if ms is None:
            return None
        best = None
        for seg in self.segs:
            if seg["s0"] - 5 <= s <= seg["s1"] + 5:
                T = ms / 1000.0 + seg["off"]
                if abs(T - s) < 3 and (best is None or abs(T - s) < abs(best - s)):
                    best = T
        return best

    # ---- 20 Hz samples
    def _samples(self):
        rows = []
        for r in self.db.execute("SELECT s, time_ms, leftTargetRPM, rightTargetRPM, leftSmoothedRPM, "
                                 "rightSmoothedRPM, leftActualRPM, rightActualRPM, mode FROM t ORDER BY s"):
            s, ms, mode = r[0], fnum(r[1]), r[8]
            vals = [fnum(v) for v in r[2:8]]
            if ms is None or ms < 0 or not isinstance(mode, str) or not MODE.match(mode):
                continue
            if any(v is not None and abs(v) > 1000 for v in vals):
                continue                    # digits run together on the radio link
            rows.append((s, ms, vals, mode))
        # Boots: s - ms/1000 is constant (plus Bluetooth latency) until millis() restarts.
        groups = []
        for row in rows:
            off = row[0] - row[1] / 1000.0
            if groups and abs(off - groups[-1]["ref"]) < 3:
                groups[-1]["rows"].append(row)
            else:
                groups.append({"ref": off, "rows": [row]})
        groups = [g for g in groups if len(g["rows"]) >= 10]   # lone garbled time_ms
        merged = []
        for g in groups:
            if merged and abs(g["ref"] - merged[-1]["ref"]) < 3:
                merged[-1]["rows"] += g["rows"]
            else:
                merged.append(g)
        self.segs, self.samples = [], []
        for k, g in enumerate(merged):
            offs = sorted(r[0] - r[1] / 1000.0 for r in g["rows"])
            off = offs[len(offs) // 20]          # least-latency end, robust to a stray row
            seg = {"off": off, "s0": g["rows"][0][0], "s1": g["rows"][-1][0], "index": {}}
            self.segs.append(seg)
            prev = -1
            for s, ms, v, mode in sorted(g["rows"], key=lambda r: r[1]):
                if ms <= prev:
                    continue
                prev = ms
                seg["index"][int(ms)] = len(self.samples)
                self.samples.append(Sample(T=ms / 1000.0 + off, s=s, ms=ms, seg=k, mode=mode,
                                           tgtL=v[0], tgtR=v[1], cmdL=v[2], cmdR=v[3], actL=v[4], actR=v[5]))
        self.T = [x.T for x in self.samples]
        self.boots = len(self.segs)

    def _motor(self):
        self.has_motor = False
        for s, ms, curL, curR, dL, dR, iL, iR in self.db.execute(
                "SELECT s, time_ms, curL, curR, dutyL, dutyR, iinL, iinR FROM motor"):
            ms = fnum(ms)
            if ms is None:
                continue
            for seg in self.segs:
                i = seg["index"].get(int(ms))
                if i is not None and abs(self.samples[i].s - s) < 2:
                    x = self.samples[i]
                    x.curL, x.curR, x.dutyL, x.dutyR, x.iinL, x.iinR = map(fnum, (curL, curR, dL, dR, iL, iR))
                    self.has_motor = True
                    break

    # ---- voltage / battery current from every source
    def _voltage(self):
        self.volts = []       # (T, side, vin, source, iin of the same reading or None)
        self.peaks = []       # 1 Hz per-VESC peaks: (T, side, ipk, iinpk, span seconds)
        self.vesc_age = []    # (T, side, age ms)
        for s, vid, side, vin, ipk, iinpk, age, iin in self.db.execute(
                "SELECT s, id, side, vin, ipk, iinpk, age, iin FROM vesc ORDER BY s"):
            side = side if side in ("L", "R") else SIDE_OF_ID.get(fnum(vid) and int(vid))
            if side is None:
                continue
            if fnum(vin) and vin > 1:
                self.volts.append((s, side, vin, "VESC", fnum(iin)))
            if fnum(ipk) is not None:
                self.peaks.append((s, side, ipk, fnum(iinpk), 1.0))
            if fnum(age) is not None:
                self.vesc_age.append((s, side, age))
        for s, vid, side, vin, iin in self.db.execute("SELECT s, id, side, vin, iin FROM vval ORDER BY s"):
            side = side if side in ("L", "R") else SIDE_OF_ID.get(fnum(vid) and int(vid))
            if side and fnum(vin) and vin > 1:
                self.volts.append((s, side, vin, "VVAL", fnum(iin)))
        # High-rate battery lines a newer firmware may send. Formats accepted:
        #   DBG BAT <ms> vinL vinR iinL iinR imotL imotR            (positional, like DBG M)
        #   DBG BAT [<ms>] vinL= vinR= iinL= iinR= imotL= imotR=     (any subset)
        #   DBG BAT [<ms>] vin=L/R iin=L/R imot=L/R
        #   DBG BAT [<ms>] side=L vin= iin= imot=                    (one line per VESC)
        #   DBG BATT <ms> ... iinMinL= iinMinR= vinMaxL= vinMaxR= lim= trips=   (1 Hz peaks)
        self.bat = []         # (T, side, vin, iin, imot)
        self.batt = []        # (T, lim, iinMinL, iinMinR, vinMaxL, vinMaxR, trips)
        for s, text in self.db.execute("SELECT s, text FROM msg WHERE text LIKE 'DBG BAT%' ORDER BY s"):
            words = text.split()
            if len(words) < 3:
                continue
            ms = fnum(chair_sql.num(words[2])) if "=" not in words[2] else None
            T = self.ms_to_T(ms, s) if ms is not None else s
            T = s if T is None else T
            d = kv_tokens(text)
            if words[1] == "BATT":
                vals = [kv_float(d, k) for k in ("lim", "iinMinL", "iinMinR", "vinMaxL", "vinMaxR", "trips")]
                self.batt.append((T,) + tuple(vals))
                for side, v in (("L", vals[3]), ("R", vals[4])):
                    if v and v > 1:
                        self.volts.append((T, side, v, "BATT max", None))
                continue
            if words[1] != "BAT":
                continue
            per = {"L": {}, "R": {}}
            if d:
                for key in ("vin", "iin", "imot"):
                    for side in "LR":
                        v = kv_float(d, key + side)
                        if v is not None:
                            per[side][key] = v
                    if key in d and "/" in d[key]:
                        parts = d[key].split("/")
                        for side, p in zip("LR", parts):
                            v = fnum(chair_sql.num(p))
                            if v is not None:
                                per[side][key] = v
                    elif key in d and d.get("side") in ("L", "R"):
                        v = kv_float(d, key)
                        if v is not None:
                            per[d["side"]][key] = v
            else:
                nums = [fnum(chair_sql.num(w)) for w in words[3:9]]
                if len(nums) == 6 and None not in nums:
                    per["L"] = {"vin": nums[0], "iin": nums[2], "imot": nums[4]}
                    per["R"] = {"vin": nums[1], "iin": nums[3], "imot": nums[5]}
            for side in "LR":
                p = per[side]
                if p:
                    self.bat.append((T, side, p.get("vin"), p.get("iin"), p.get("imot")))
                    if p.get("vin") and p["vin"] > 1:
                        self.volts.append((T, side, p["vin"], "BAT", p.get("iin")))
        self.faults = []      # (T, side, code, name, vin, imot, iin)
        for s, ms, vid, side, code, name, vin, imot, iin in self.db.execute(
                "SELECT s, time_ms, id, side, code, name, vin, imot, iin FROM vfault ORDER BY s"):
            side = side if side in ("L", "R") else SIDE_OF_ID.get(fnum(vid) and int(vid), "?")
            T = self.ms_to_T(fnum(ms), s)
            T = s if T is None else T
            self.faults.append((T, side, int(code) if fnum(code) is not None else -1, str(name), fnum(vin),
                                fnum(imot), fnum(iin)))
            if fnum(vin) and vin > 1:
                self.volts.append((T, side, vin, "VFAULT", fnum(iin)))
        # Readings under 40 V are a VESC powering up or down (4.8 V DRV faults at boot), not the pack
        # (regen_limit.h's VIN_VALID uses the same line).
        # Above 70 V is a line the radio garbled ("53.9" arriving as "539.0" read as a
        # trip, 2026-12-01): the VESCs fault OVER_VOLTAGE at 57 V, so no real reading gets there.
        self.volts = sorted((v for v in self.volts if VIN_VALID <= v[2] <= 70.0), key=lambda v: v[0])
        self.volt_by_side = {side: [v for v in self.volts if v[1] == side] for side in "LR"}

    def _events(self):
        self.events = []      # (T, kind, detail)
        for s, ms, kind, detail in self.db.execute("SELECT s, time_ms, kind, detail FROM evt ORDER BY s"):
            T = self.ms_to_T(fnum(ms), s)
            self.events.append((s if T is None else T, kind, detail or ""))
        self.links = []       # (s, text): tap link up/down, firmware boots
        for s, text in self.db.execute("SELECT s, text FROM msg WHERE kind IN ('TAP') OR text LIKE 'DBG BOOT%' "
                                       "ORDER BY s"):
            self.links.append((s, text))

    def _limits(self):
        """Battery regen limit in force over time: (T, amps (negative), source)."""
        self.limits = []
        for row in self.batt:
            if row[1] is not None:
                self.limits.append((row[0], -abs(row[1]), "DBG BATT"))
        for s, text in self.db.execute("SELECT s, text FROM msg WHERE text LIKE 'DBG REGEN set=%' ORDER BY s"):
            d = kv_tokens(text)
            if d.get("ok") == "1" and kv_float(d, "readback") is not None:
                self.limits.append((s, -abs(kv_float(d, "readback")), "DBG REGEN"))
        self.vconf = self._vconf()
        for T, vid, vals in self.vconf:
            if "l_in_current_min" in vals:
                self.limits.append((T, vals["l_in_current_min"], "VESC conf"))
        self.limits.sort(key=lambda x: x[0])

    def _vconf(self):
        """Every complete VESC mcconf dump: (T, id, decoded fields)."""
        out, bufs = [], {}
        if not hasattr(vesc_conf.layout, "cache_info"):
            # vesc_conf.decode() re-reads the field list from the C source on every call
            vesc_conf.layout = functools.lru_cache(None)(vesc_conf.layout)
        for s, text in self.db.execute("SELECT s, text FROM msg WHERE text LIKE 'DBG VCONF%' ORDER BY s"):
            m = VCONF.search(text)
            if not m or int(m[2]) != 14:
                continue
            vid, n, off, hx = int(m[1]), int(m[3]), int(m[4]), m[5]
            if len(hx) != 2 * min(24, n - off):
                continue
            b = bufs.get(vid)
            if b is None or b[0] != n or off == 0:
                b = bufs[vid] = [n, bytearray(n), set()]
            chunk = bytes.fromhex(hx)
            b[1][off:off + len(chunk)] = chunk
            b[2].update(range(off, off + len(chunk)))
            if len(b[2]) == n:
                del bufs[vid]
                if struct.unpack(">I", bytes(b[1][1:5]))[0] != vesc_conf.SIG["mcconf"]:
                    continue
                try:
                    vals, _ = vesc_conf.decode("mcconf", bytes(b[1][1:]))
                except (IndexError, struct.error, ValueError, OSError):
                    continue
                out.append((s, vid, vals))
        return out

    # ---- queries
    def limit_at(self, T):
        """Regen limit in force at T: the latest reading before it, or (the VESC conf dump comes a
        while after boot) the first one in the log."""
        best = None
        for t, a, src in self.limits:
            if t <= T + 0.5 or best is None:
                best = (a, src)
            else:
                break
        return best

    def index_range(self, t0, t1):
        return bisect.bisect_left(self.T, t0), bisect.bisect_right(self.T, t1)

    def volts_in(self, t0, t1):
        return [v for v in self.volts if t0 <= v[0] <= t1]

    def rates(self):
        """Samples per second of each stream over the time the chair was talking."""
        span = (self.T[-1] - self.T[0]) if len(self.T) > 1 else 0
        if span <= 0:
            return {}
        # Time the chair was actually talking (holes over 1 s left out: link down, power off).
        up = sum(b.T - a.T for a, b in zip(self.samples, self.samples[1:]) if 0 < b.T - a.T <= 1.0) or span
        out = {"speed": len(self.T) / up}
        if self.has_motor:
            out["current"] = sum(1 for x in self.samples if x.curL is not None) / up
        span = up
        for side in "LR":
            out["volt" + side] = len(self.volt_by_side[side]) / span
        if self.bat:
            out["bat"] = len(self.bat) / 2 / span
        return out


def gap_ok(samples, i, j, max_gap=0.2):
    """No telemetry hole (Bluetooth dropout, reboot) between samples i..j."""
    return all(samples[k + 1].T - samples[k].T <= max_gap and samples[k + 1].seg == samples[k].seg
               for k in range(i, j))


def smooth(values, half):
    """Centred moving average over 2*half+1 points (None-safe)."""
    out = []
    for i in range(len(values)):
        win = [v for v in values[max(0, i - half):i + half + 1] if v is not None]
        out.append(sum(win) / len(win) if win else None)
    return out


def deriv(times, values):
    """Central difference (None where it can't be taken or spans a gap)."""
    out = [None] * len(values)
    for i in range(1, len(values) - 1):
        a, b = values[i - 1], values[i + 1]
        dt = times[i + 1] - times[i - 1]
        if a is not None and b is not None and 0 < dt <= 0.3:
            out[i] = (b - a) / dt
    return out


def percentile(values, p):
    vals = sorted(v for v in values if v is not None)
    if not vals:
        return None
    k = (len(vals) - 1) * p / 100.0
    lo = int(math.floor(k))
    hi = min(lo + 1, len(vals) - 1)
    return vals[lo] + (vals[hi] - vals[lo]) * (k - lo)


def fmt(v, spec=".2f", none="-"):
    return none if v is None else format(v, spec)


# --------------------------------------------------------------------------- HTML

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
:root{--surface:#fcfcfb;--ink:#0b0b0b;--ink2:#52514e;--grid:#e6e5e1;--box:#f0efec;--l:#2a78d6;--r:#eb6834;--n:#8a8984;--bad:#c62828}
@media (prefers-color-scheme:dark){:root:not([data-theme="light"]){--surface:#1a1a19;--ink:#f0efec;--ink2:#c3c2b7;--grid:#3a3a37;--box:#252523;--l:#3987e5;--r:#d95926;--n:#8a8984;--bad:#ef5350}}
:root[data-theme="dark"]{--surface:#1a1a19;--ink:#f0efec;--ink2:#c3c2b7;--grid:#3a3a37;--box:#252523;--l:#3987e5;--r:#d95926;--n:#8a8984;--bad:#ef5350}
body{margin:0;padding:16px;background:var(--surface);color:var(--ink);font:14px/1.45 system-ui,sans-serif;max-width:1100px}
h1{font-size:18px;margin:0 0 4px}h2{font-size:15px;margin:26px 0 2px;border-top:1px solid var(--grid);padding-top:14px}
h3{font-size:12px;margin:8px 0 0;color:var(--ink2);font-weight:600}p{margin:0 0 8px;color:var(--ink2)}
.flag{color:var(--bad);font-weight:600}
.legend{display:flex;gap:16px;flex-wrap:wrap;color:var(--ink2);margin:6px 0;position:sticky;top:0;background:var(--surface);padding:4px 0;z-index:2}
.key{display:inline-flex;align-items:center;gap:6px}.sw{width:16px;height:0;border-top:2px solid;display:inline-block}
.chart{position:relative}svg{width:100%;height:auto;display:block;touch-action:none}
.tip{position:absolute;pointer-events:none;background:var(--surface);border:1px solid var(--grid);border-radius:6px;padding:4px 8px;font-size:12px;display:none;white-space:nowrap;z-index:3}
pre{background:var(--box);padding:10px;border-radius:8px;overflow-x:auto;font-size:12px}
</style></head><body>
<h1>__TITLE__</h1>
<p>__SUBTITLE__</p>
<div class="legend">__LEGEND__</div>
<pre>__TABLE__</pre>
<div id="charts"></div>
<script>
const D=__DATA__;
const W=1000,H=150,M={l:52,r:12,t:8,b:20};
const ns='http://www.w3.org/2000/svg';
function nice(span){const raw=span/4,p=Math.pow(10,Math.floor(Math.log10(raw||1))),f=raw/p;return (f<1.5?1:f<3?2:f<7?5:10)*p;}
function group(g){
  const box=document.getElementById('charts');const h=document.createElement('h2');h.textContent=g.title;box.append(h);
  if(g.note){const p=document.createElement('p');p.innerHTML=g.note;box.append(p);}
  const x0=g.x0,x1=g.x1,X=v=>M.l+(v-x0)/(x1-x0||1)*(W-M.l-M.r);const crosses=[];const tips=[];
  for(const pn of g.panels){
    const t=document.createElement('h3');t.textContent=pn.title;box.append(t);
    const el=document.createElement('div');el.className='chart';box.append(el);
    const ys=pn.series.flatMap(s=>s.pts.map(p=>p[1])).filter(v=>v!==null);
    if(!ys.length){el.textContent='Not in the log.';continue;}
    let y0=Math.min(...ys,pn.zero?0:Infinity),y1=Math.max(...ys,pn.zero?0:-Infinity);if(y1-y0<pn.minSpan){const c=(y0+y1)/2;y0=c-pn.minSpan/2;y1=c+pn.minSpan/2;}
    const pad=(y1-y0)*0.08;y0-=pad;y1+=pad;const Y=v=>H-M.b-(v-y0)/(y1-y0)*(H-M.t-M.b);
    const svg=document.createElementNS(ns,'svg');svg.setAttribute('viewBox',`0 0 ${W} ${H}`);
    const add=(tag,a,text)=>{const e=document.createElementNS(ns,tag);for(const k in a)e.setAttribute(k,a[k]);if(text!==undefined)e.textContent=text;svg.appendChild(e);return e;};
    const st=nice(y1-y0);for(let v=Math.ceil(y0/st)*st;v<=y1;v+=st){const vv=+v.toFixed(6);add('line',{x1:M.l,x2:W-M.r,y1:Y(vv),y2:Y(vv),stroke:'var(--grid)','stroke-width':vv===0?1.5:1});add('text',{x:M.l-6,y:Y(vv)+4,'text-anchor':'end','font-size':11,fill:'var(--ink2)'},vv);}
    const xs=nice(x1-x0);for(let v=Math.ceil(x0/xs)*xs;v<=x1;v+=xs){const vv=+v.toFixed(6);add('text',{x:X(vv),y:H-5,'text-anchor':'middle','font-size':11,fill:'var(--ink2)'},vv+' s');}
    for(const m of g.marks){add('line',{x1:X(m[0]),x2:X(m[0]),y1:M.t,y2:H-M.b,stroke:m[2]?'var(--bad)':'var(--n)','stroke-dasharray':'3 3'});if(pn===g.panels[0])add('text',{x:X(m[0])+3,y:M.t+10,'font-size':10,fill:m[2]?'var(--bad)':'var(--ink2)'},m[1]);}
    const path=pts=>{let d='',pen=false;for(const [x,y] of pts){if(y===null){pen=false;continue;}d+=(pen?'L':'M')+X(x).toFixed(1)+' '+Y(y).toFixed(1);pen=true;}return d;};
    for(const s of pn.series){
      if(s.dots){for(const [x,y] of s.pts)if(y!==null)add('circle',{cx:X(x),cy:Y(y),r:4,fill:`var(${s.c})`,stroke:'var(--surface)','stroke-width':2});}
      else add('path',{d:path(s.pts),fill:'none',stroke:`var(${s.c})`,'stroke-width':s.w||2,'stroke-dasharray':s.dash||'','stroke-linejoin':'round'});
    }
    const cross=add('line',{y1:M.t,y2:H-M.b,stroke:'var(--ink2)','stroke-width':1,visibility:'hidden'});crosses.push(cross);
    const tip=document.createElement('div');tip.className='tip';el.append(svg,tip);tips.push([tip,pn,el]);
    const move=ev=>{const b=svg.getBoundingClientRect();const t=x0+((ev.clientX-b.left)/b.width*W-M.l)/(W-M.l-M.r)*(x1-x0);show(t);};
    svg.addEventListener('pointermove',move);svg.addEventListener('pointerleave',()=>{for(const c of crosses)c.setAttribute('visibility','hidden');for(const [tp] of tips)tp.style.display='none';});
  }
  function show(t){
    for(const c of crosses){c.setAttribute('x1',X(t));c.setAttribute('x2',X(t));c.setAttribute('visibility','visible');}
    for(const [tip,pn,el] of tips){
      let html=`<b>${t.toFixed(2)} s</b>`;
      for(const s of pn.series){let best=null;for(const p of s.pts)if(p[1]!==null&&(best===null||Math.abs(p[0]-t)<Math.abs(best[0]-t)))best=p;
        if(best&&Math.abs(best[0]-t)<(s.dots?0.6:0.15))html+=` &middot; ${s.name} ${best[1].toFixed(pn.dp)}`;}
      tip.innerHTML=html;tip.style.display='block';const bw=el.getBoundingClientRect().width;tip.style.left=Math.min(X(t)/W*bw+12,bw-260)+'px';tip.style.top='4px';
    }
  }
}
for(const g of D)group(g);
</script></body></html>
"""


def bridge(pts, max_gap=0.25):
    """Chart points with missing samples dropped, so a line runs over a lost radio row; a None is kept
    only where the hole is longer than max_gap s (a real gap stays visible)."""
    out, last = [], None
    for t, v in pts:
        if v is None:
            continue
        if last is not None and t - last > max_gap:
            out.append([round((t + last) / 2, 3), None])
        out.append([t, v])
        last = t
    return out


def write_page(path, title, subtitle, legend, table_lines, groups):
    """groups: [{title, note, x0, x1, marks: [[t, label, bad]], panels: [{title, dp, zero, minSpan,
    series: [{name, c ('--l'|'--r'|'--n'), dash, w, dots, pts: [[t, v|None]]}]}]}]"""
    import html as h
    for g in groups:
        for pn in g["panels"]:
            for ser in pn["series"]:
                if not ser.get("dots"):
                    ser["pts"] = bridge(ser["pts"])
    keys = "".join(f'<span class="key"><span class="sw" style="border-color:var({c});border-top-style:'
                   f'{"dashed" if dash else "solid"}"></span>{h.escape(name)}</span>' for name, c, dash in legend)
    page = (PAGE.replace("__TITLE__", h.escape(title)).replace("__SUBTITLE__", h.escape(subtitle))
            .replace("__LEGEND__", keys).replace("__TABLE__", h.escape("\n".join(table_lines)))
            .replace("__DATA__", json.dumps(groups, separators=(",", ":"))))
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(page)


def default_html(prefix, log_path, since=None):
    stem = os.path.basename(log_path).split(".")[0]
    if stem == "current":
        stem = "live"
    if since:
        stem += "-from" + since.replace(":", "")
    return os.path.join(EXPERIMENTS, f"{prefix}-{stem}.html")
