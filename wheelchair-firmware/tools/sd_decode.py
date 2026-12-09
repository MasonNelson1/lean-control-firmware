r"""Decode a ride log from the chair's SD card (LEANnnnn.BIN, pulled with sd_pull.py).

    python -X utf8 tools\sd_decode.py logs\sd\LEAN0007.BIN        # writes LEAN0007.csv and LEAN0007.tap.csv next to it
    python -X utf8 tools\sd_decode.py logs\sd\*.BIN --out-dir X
    python -X utf8 tools\chair_sql.py --file logs\sd\LEAN0007.BIN "SELECT ..."   # no decoding step needed

Two outputs per file:
  NAME.csv      one row per 50 Hz sample, every logged field as a column (see COLUMNS).
  NAME.tap.csv  the same data written as the Bluetooth tap would have logged it:
                the telemetry row, DBG R, DBG COP, DBG M, DBG SLIP per sample, and the
                stored text lines (DBG EVT, DBG VFAULT, DBG SYS, DBG BATT, DBG SD, ...).
                Every tool that takes --file reads it; chair_sql.py, brake_report.py,
                lowspeed_report.py and drag_asym.py also take the .BIN itself.

The format is in src/sd_log.h. In short: 512-byte sectors, each with a magic,
the file number, its index and a CRC-32; sector 0 is the file header; the rest
carry whole records (type, length, payload). Reading stops at the first sector
that is not this file's next one: a file that was not closed (the power went) is
followed by whatever the card held before.

What the tap format gets from an SD log, and what it does not:
  - `t` at 50 Hz (not 20): time_ms, speed, turn, target/smoothed/actual RPM, stopped, mode.
    F, B, L, R, total, userWeight and the boost currents are not logged: NULL.
    The actual RPM goes NULL once the VESC's last STATUS_1 is 255 ms old (500 over Bluetooth).
  - `raw`, `cop` (total NULL), `motor` (cur, duty, iin, vin; the smoother's internals
    pid/acc/rate/int/lim are not logged: NULL).
  - `slip` while the chair rolls (mean wheel speed over 0.2 m/s, any mode): yawGyroL/R as
    logged; yawWheels and accL/accR recomputed here from the wheel speeds (0.60 m track
    estimate, 90 ms low-pass, as the firmware does); ageL/ageR are not logged: 0 with a
    reading, 9999 without.
  - `evt`, `vfault`, `sys`, `batt` from the stored lines, and `msg` for the rest
    (`kind` = 'SD' for this decoder's own notes: file header, dropped records, end of log).
  - Not in an SD log at all: `blc`, `sens`, `corner`, `vesc`, `vval`, `io`, `btn`.
  - host_time is the Teensy's uptime (00:00:00.000 at power-on), not the time of day.
"""

import argparse
import csv
import glob
import math
import os
import struct
import sys
import zlib

SECTOR = 512
SECTOR_HEADER = 12
PAYLOAD_MAX = SECTOR - SECTOR_HEADER - 4
FILE_MAGIC = b"LEANSDL1"
SECTOR_MAGIC = 0x4453
FORMAT_VERSION = 1
REC_PAD, REC_SAMPLE, REC_TEXT, REC_DROP = 0, 1, 2, 3
SAMPLE = struct.Struct("<IBBBB12hHH2h4h4H2hBB")  # 62 bytes, src/sd_log.h struct Sample
NAN_I16 = -32768
MODES = ("LEAN", "REMOTE", "DISARM", "ASSIST")
FLAG_GUARD_L, FLAG_GUARD_R, FLAG_SEATED, FLAG_SAFETY_BRAKE, FLAG_STOPPED, FLAG_RPM_DRIVE = 1, 2, 4, 8, 16, 32
FLAG_TORQUE = 64  # Option B (torque_loop.h): the wheels were on Teensy current control; 0 on every older build

# The tap log's header (tools/chair_tap.py HEADER).
TAP_HEADER = ("host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,"
              "leftSmoothedRPM,rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,"
              "leftBoostCurrent,rightBoostCurrent,mode")
# NAME.csv, in this order.
COLUMNS = ["time_ms", "mode", "speed", "turn", "targetL", "targetR", "sentL", "sentR", "rpmL", "rpmR",
           "ageL", "ageR", "motorL", "motorR", "batteryL", "batteryR", "vinL", "vinR", "dutyL", "dutyR",
           "copX", "copY", "copDx", "copDy", "rawF", "rawB", "rawL", "rawR", "yawL", "yawR", "pivot",
           "brakeLevel", "guardL", "guardR", "seated", "safetyBrake", "stopped", "rpmDrive", "torque"]

# Same numbers as the firmware and tools/drive_log.py use.
CIRC_M = 74.75 * 0.0254   # wheel circumference (setting "Wheel circumference" can override it on the chair)
TRACK_M = 0.60            # brakecomp::TrackWidthEstimateM: an estimate, not measured
ACCEL_TAU_S = 0.09        # the firmware's wheel-acceleration low-pass
ROLLING_MS = 0.2          # DBG SLIP is sent above this mean wheel speed


class Log:
    def __init__(self):
        self.header = {}
        self.items = []        # in file order: ("sample", dict) | ("text", ms, str) | ("drop", records, bytes)
        self.sectors = 0       # data sectors read
        self.sectors_in_file = 0
        self.end = ""          # why reading stopped
        self.bad_records = 0   # sectors whose records did not parse to the end

    @property
    def samples(self):
        return [i[1] for i in self.items if i[0] == "sample"]

    @property
    def texts(self):
        return [(i[1], i[2]) for i in self.items if i[0] == "text"]

    @property
    def dropped(self):
        drops = [i for i in self.items if i[0] == "drop"]
        return (drops[-1][1], drops[-1][2]) if drops else (0, 0)


class NotALog(ValueError):
    pass


def _f(value, scale):
    return math.nan if value == NAN_I16 else value / scale


def _sample(payload):
    v = SAMPLE.unpack(payload)
    ms, mode, flags, age_l, age_r = v[0:5]
    s16 = v[5:17]
    return {
        "time_ms": ms, "mode": MODES[mode] if mode < len(MODES) else f"MODE{mode}",
        "speed": _f(s16[0], 10000), "turn": _f(s16[1], 10000),
        "targetL": _f(s16[2], 100), "targetR": _f(s16[3], 100), "sentL": _f(s16[4], 100), "sentR": _f(s16[5], 100),
        "rpmL": _f(s16[6], 100), "rpmR": _f(s16[7], 100), "ageL": age_l, "ageR": age_r,
        "motorL": _f(s16[8], 100), "motorR": _f(s16[9], 100),
        "batteryL": _f(s16[10], 100), "batteryR": _f(s16[11], 100),
        "vinL": v[17] / 100, "vinR": v[18] / 100, "dutyL": _f(v[19], 10000), "dutyR": _f(v[20], 10000),
        "copX": _f(v[21], 1000), "copY": _f(v[22], 1000), "copDx": _f(v[23], 1000), "copDy": _f(v[24], 1000),
        "rawF": v[25], "rawB": v[26], "rawL": v[27], "rawR": v[28],
        "yawL": _f(v[29], 1000), "yawR": _f(v[30], 1000), "pivot": v[31] / 255, "brakeLevel": v[32] / 255,
        "guardL": int(bool(flags & FLAG_GUARD_L)), "guardR": int(bool(flags & FLAG_GUARD_R)),
        "seated": int(bool(flags & FLAG_SEATED)), "safetyBrake": int(bool(flags & FLAG_SAFETY_BRAKE)),
        "stopped": int(bool(flags & FLAG_STOPPED)), "rpmDrive": int(bool(flags & FLAG_RPM_DRIVE)),
        "torque": int(bool(flags & FLAG_TORQUE)),
    }


def decode(data):
    """bytes of a .BIN -> Log. Raises NotALog when sector 0 is not a file header."""
    log = Log()
    if len(data) < SECTOR or data[:8] != FILE_MAGIC:
        raise NotALog("not a LEAN SD log (no LEANSDL1 header)")
    head = data[:SECTOR]
    if struct.unpack_from("<I", head, SECTOR - 4)[0] != zlib.crc32(head[:SECTOR - 4]):
        raise NotALog("the file header's CRC is wrong")
    version, sector_size, stamp, number, boot, part, sample_size = struct.unpack_from("<HHIIIHH", head, 8)
    if version != FORMAT_VERSION or sector_size != SECTOR or sample_size != SAMPLE.size:
        raise NotALog(f"format version {version} (sector {sector_size}, sample {sample_size}): this decoder reads "
                      f"version {FORMAT_VERSION}")
    log.header = {"version": version, "stamp": f"{stamp:08x}", "file": number, "boot": boot, "part": part}
    log.sectors_in_file = len(data) // SECTOR - 1
    index = 1
    while True:
        sector = data[index * SECTOR:(index + 1) * SECTOR]
        if len(sector) < SECTOR:
            log.end = "end of file" if not sector else "end of file (a part sector at the end was ignored)"
            break
        magic, used, file_number, seq = struct.unpack_from("<HHII", sector, 0)
        crc_ok = struct.unpack_from("<I", sector, SECTOR - 4)[0] == zlib.crc32(sector[:SECTOR - 4])
        if magic != SECTOR_MAGIC or file_number != number or seq != index or used > PAYLOAD_MAX or not crc_ok:
            why = ("CRC wrong (a write the power cut short)" if magic == SECTOR_MAGIC and file_number == number
                   and seq == index else "not this file's data (the unwritten rest of the file)")
            log.end = f"sector {index}: {why}"
            break
        payload = sector[SECTOR_HEADER:SECTOR_HEADER + used]
        at = 0
        while at + 2 <= len(payload) and payload[at] != REC_PAD:
            kind, length = payload[at], payload[at + 1]
            body = payload[at + 2:at + 2 + length]
            if len(body) < length:
                log.bad_records += 1
                break
            if kind == REC_SAMPLE and length == SAMPLE.size:
                log.items.append(("sample", _sample(body)))
            elif kind == REC_TEXT and length >= 4:
                log.items.append(("text", struct.unpack_from("<I", body)[0], body[4:].decode("utf-8", "replace")))
            elif kind == REC_DROP and length == 8:
                log.items.append(("drop", *struct.unpack("<II", body)))
            # Any other type: a newer firmware's record. Its length says how far to skip.
            at += 2 + length
        log.sectors += 1
        index += 1
    return log


def read(path):
    with open(path, "rb") as f:
        return decode(f.read())


# ---------------------------------------------------------------- outputs
def _num(v, digits):
    return "nan" if isinstance(v, float) and math.isnan(v) else f"{v:.{digits}f}"


def uptime(ms):
    """Teensy millis -> the tap log's HH:MM:SS.mmm column (uptime, not the time of day)."""
    ms %= 86400000
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d}.{ms % 1000:03d}"


def write_csv(log, path):
    digits = {"speed": 4, "turn": 4, "dutyL": 4, "dutyR": 4, "copX": 3, "copY": 3, "copDx": 3, "copDy": 3,
              "yawL": 3, "yawR": 3, "pivot": 3, "brakeLevel": 3}
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for s in log.samples:
            w.writerow([_num(s[c], digits.get(c, 2)) if isinstance(s[c], float) else s[c] for c in COLUMNS])


class _WheelAccel:
    """Each wheel's own acceleration, m/s², the way brake_lean_comp.h does it: the
    speed change between samples through a 90 ms low-pass weighted by the real gap."""

    def __init__(self):
        self.prev = None
        self.accel = [0.0, 0.0]

    def update(self, s):
        speeds = (s["rpmL"] * CIRC_M / 60, s["rpmR"] * CIRC_M / 60)
        if self.prev is not None:
            dt = (s["time_ms"] - self.prev[0]) / 1000
            if 0 < dt <= 0.1:
                k = dt / (ACCEL_TAU_S + dt)
                for i in range(2):
                    self.accel[i] += k * ((speeds[i] - self.prev[1][i]) / dt - self.accel[i])
            else:
                self.accel = [0.0, 0.0]  # a gap (dropped records, a silent VESC): start over
        self.prev = (s["time_ms"], speeds)
        return self.accel


def tap_lines(log, name=""):
    """The log as tap-format lines (header first, no newlines), for chair_sql.load_lines()."""
    yield TAP_HEADER
    h = log.header
    yield (f"{uptime(0)},SD FILE name={name or '?'} stamp={h['stamp']} file={h['file']} boot={h['boot']} "
           f"part={h['part']}")
    accel = _WheelAccel()
    last_ms = 0
    for item in log.items:
        if item[0] == "text":
            last_ms = item[1]
            yield f"{uptime(item[1])},{item[2]}"
            continue
        if item[0] == "drop":
            yield (f"{uptime(last_ms)},SD DROP records={item[1]} bytes={item[2]} (totals since power-on; the RAM "
                   "buffer was full and the oldest data went)")
            continue
        s = item[1]
        ms = last_ms = s["time_ms"]
        t = uptime(ms)
        yield f"{t},DBG R {ms} {s['rawF']} {s['rawB']} {s['rawL']} {s['rawR']}"
        yield (f"{t},DBG COP {ms} {_num(s['copX'], 3)} {_num(s['copY'], 3)} {_num(s['copDx'], 3)} "
               f"{_num(s['copDy'], 3)} nan")
        yield (f"{t},DBG M {ms} {s['motorL']:.2f} {s['motorR']:.2f} {s['dutyL']:.4f} {s['dutyR']:.4f} "
               f"{s['batteryL']:.2f} {s['batteryR']:.2f} nan nan nan nan nan nan nan nan nan "
               f"{s['vinL']:.2f} {s['vinR']:.2f}")
        live = s["rpmDrive"]
        cmd = [_num(s[k], 2) if live else "nan" for k in ("targetL", "targetR", "sentL", "sentR")]
        actual = [_num(s[k], 2) if s[a] < 255 else "nan" for k, a in (("rpmL", "ageL"), ("rpmR", "ageR"))]
        yield (f"{t},{ms},nan,nan,nan,nan,nan,nan,{s['speed']:.4f},{s['turn']:.4f},{cmd[0]},{cmd[1]},{cmd[2]},{cmd[3]},"
               f"{s['stopped']},{actual[0]},{actual[1]},nan,nan,{s['mode']}")
        acc = accel.update(s)
        left, right = s["rpmL"] * CIRC_M / 60, s["rpmR"] * CIRC_M / 60
        if abs(left + right) / 2 > ROLLING_MS:
            yaw = [_num(s[k], 2) for k in ("yawL", "yawR")]
            ages = ["9999" if y == "nan" else "0" for y in yaw]
            yield (f"{t},DBG SLIP {ms} {(right - left) / TRACK_M:.2f} {yaw[0]} {yaw[1]} {ages[0]} {ages[1]} "
                   f"{acc[0]:.2f} {acc[1]:.2f} {s['motorL']:.1f} {s['motorR']:.1f}")
    records, dropped_bytes = log.dropped
    yield (f"{uptime(last_ms)},SD END sectors={log.sectors} of {log.sectors_in_file} samples={len(log.samples)} "
           f"dropped={records}/{dropped_bytes} stopped: {log.end}")


def write_tap(log, path, name=""):
    with open(path, "w", newline="", encoding="utf-8") as f:
        for line in tap_lines(log, name):
            f.write(line + "\n")


def summary(log):
    samples = log.samples
    span = (samples[-1]["time_ms"] - samples[0]["time_ms"]) / 1000 if samples else 0.0
    rate = (len(samples) - 1) / span if span > 0 else 0.0
    records, dropped_bytes = log.dropped
    text = (f"build {log.header['stamp']}, file {log.header['file']} (boot {log.header['boot']}, part "
            f"{log.header['part']}): {len(samples)} samples over {span:.1f} s ({rate:.1f}/s), {len(log.texts)} text "
            f"lines, {log.sectors} sectors")
    if records:
        text += f"; DROPPED {records} records ({dropped_bytes} bytes): the RAM buffer filled while the chair moved"
    if log.bad_records:
        text += f"; {log.bad_records} sector(s) with a damaged record"
    return text + f". Stopped at {log.end}."


def main(argv=None):
    ap = argparse.ArgumentParser(description="Decode LEANnnnn.BIN ride logs from the chair's SD card.")
    ap.add_argument("files", nargs="+", help="a .BIN file, or a pattern such as logs\\sd\\*.BIN")
    ap.add_argument("--out-dir", help="where the .csv and .tap.csv go (default: next to each .BIN)")
    a = ap.parse_args(argv)
    paths = [p for pattern in a.files for p in (sorted(glob.glob(pattern)) or [pattern])]
    failed = 0
    for path in paths:
        name = os.path.basename(path)
        try:
            log = read(path)
        except (OSError, NotALog) as e:
            print(f"DECODE FAILED: {name}: {e}")
            failed += 1
            continue
        base = os.path.join(a.out_dir or os.path.dirname(path), os.path.splitext(name)[0])
        if a.out_dir:
            os.makedirs(a.out_dir, exist_ok=True)
        write_csv(log, base + ".csv")
        write_tap(log, base + ".tap.csv", name)
        print(f"DECODE OK: {name}: {summary(log)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
