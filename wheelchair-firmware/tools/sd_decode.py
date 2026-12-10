r"""Decode a ride log from the chair's SD card (LEANnnnn.BIN, pulled with sd_pull.py).

    python -X utf8 tools\sd_decode.py logs\sd\LEAN0007.BIN        # writes LEAN0007.csv and LEAN0007.tap.csv next to it
    python -X utf8 tools\sd_decode.py logs\sd\*.BIN --out-dir X
    python -X utf8 tools\chair_sql.py --file logs\sd\LEAN0007.BIN "SELECT ..."   # no decoding step needed

Outputs per file:
  NAME.csv      one row per 50 Hz sample, every logged field as a column (see COLUMNS).
  NAME.<kind>.csv  the all-data records (src/alldata.h, 2026-12-09), one CSV per kind the
                file holds, one row per record, every field a column:
                  ctrl       every control tick: lean command, wheel targets, smoother, raw seat
                             counts, the CAN command each VESC was sent (cmdTypeL/cmdL in wheel RPM,
                             A or duty, cmdRawL as sent)
                  internals  50 Hz: smoother internals, caps, compensation shifts, side-forward
                             suppression, braking and intent estimators
                  imu        every VESC IMU reply: roll/pitch/yaw (rad), acc (g), gyro (deg/s), mag, q0-q3
                  values     every GET_VALUES / GET_VALUES_SELECTIVE reply, all fields decoded
                  vstatus    10 Hz per VESC: CAN STATUS_1..6 as last received, with their ages (ms)
                  teensy     10 Hz: loop timing, CPU temperature, CAN/Bluetooth counters, knobs, buttons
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
  - Not in an SD log as text: `blc`, `vesc`, `vval`, `btn` (the all-data build keeps their
    values in the binary records above instead), and before 2026-12-09 `sens`, `corner`, `io`
    (the all-data build keeps those lines, outside quiet moments).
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
# The all-data log (src/alldata.h, src/sd_log.h records 4-9).
REC_CTRL, REC_INTERNALS, REC_IMU, REC_VALUES, REC_VSTATUS, REC_TEENSY = 4, 5, 6, 7, 8, 9
SAMPLE = struct.Struct("<IBBBB12hHH2h4h4H2hBB")  # 62 bytes, src/sd_log.h struct Sample
CTRL = struct.Struct("<IBBBBii2h6h4H")            # 40, struct Ctrl
INTERNALS = struct.Struct("<I26hBB5hH")           # 70, struct Internals
IMU = struct.Struct("<IBBH16h")                   # 40, struct Imu
VSTATUS = struct.Struct("<IB6B48s")               # 59, struct VescFrames
TEENSY = struct.Struct("<IHHBBhIIBBHHBBBBBBHHIIhB")  # 47, struct Teensy
ERPM_PER_WHEEL_RPM = 14.5454 * 4.0                # src/vesc_can.h VESC_ERPM_PER_WHEEL_RPM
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

    def records(self, kind):
        """The all-data records of one kind ("ctrl", "internals", "imu", "values", "vstatus", "teensy"), as dicts."""
        return [i[1] for i in self.items if i[0] == kind]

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


# ---------------------------------------------------------------- the all-data records
CMD_NAMES = {0: "duty", 1: "current", 2: "brake", 3: "rpm", 15: ""}
FAULTS = ("NONE", "OVER_VOLTAGE", "UNDER_VOLTAGE", "DRV", "ABS_OVER_CURRENT", "OVER_TEMP_FET", "OVER_TEMP_MOTOR",
          "GATE_DRIVER_OVER_VOLTAGE", "GATE_DRIVER_UNDER_VOLTAGE", "MCU_UNDER_VOLTAGE", "BOOTING_FROM_WATCHDOG_RESET",
          "ENCODER_SPI", "ENCODER_SINCOS_BELOW_MIN_AMPLITUDE", "ENCODER_SINCOS_ABOVE_MAX_AMPLITUDE", "FLASH_CORRUPTION",
          "HIGH_OFFSET_CURRENT_SENSOR_1", "HIGH_OFFSET_CURRENT_SENSOR_2", "HIGH_OFFSET_CURRENT_SENSOR_3",
          "UNBALANCED_CURRENTS", "BRK", "RESOLVER_LOT", "RESOLVER_DOS", "RESOLVER_LOS", "FLASH_CORRUPTION_APP_CFG",
          "FLASH_CORRUPTION_MC_CFG", "ENCODER_NO_MAGNET", "ENCODER_MAGNET_TOO_STRONG", "PHASE_FILTER", "ENCODER_FAULT",
          "LV_OUTPUT_FAULT")


def _cmd(kind, raw):
    """A CAN command's int32 payload in its own unit: wheel RPM, A, or duty."""
    if kind == 3:
        return raw / ERPM_PER_WHEEL_RPM
    if kind in (1, 2):
        return raw / 1000
    if kind == 0:
        return raw / 100000
    return math.nan


def _ctrl(p):
    v = CTRL.unpack(p)
    ms, mode, flags, types, counts, cmd_l, cmd_r = v[:7]
    s = v[7:9]
    rpm = v[9:15]
    tl, tr = types & 0x0F, types >> 4
    return {
        "time_ms": ms, "mode": MODES[mode] if mode < len(MODES) else f"MODE{mode}",
        "speed": _f(s[0], 10000), "turn": _f(s[1], 10000),
        "targetL": _f(rpm[0], 100), "targetR": _f(rpm[1], 100), "sentL": _f(rpm[2], 100), "sentR": _f(rpm[3], 100),
        "pidL": _f(rpm[4], 100), "pidR": _f(rpm[5], 100),
        "cmdTypeL": CMD_NAMES.get(tl, f"type{tl}"), "cmdL": _cmd(tl, cmd_l), "cmdRawL": cmd_l, "cmdCountL": counts & 0x0F,
        "cmdTypeR": CMD_NAMES.get(tr, f"type{tr}"), "cmdR": _cmd(tr, cmd_r), "cmdRawR": cmd_r, "cmdCountR": counts >> 4,
        "rawF": v[15], "rawB": v[16], "rawL": v[17], "rawR": v[18],
        "guardL": flags & 1, "guardR": flags >> 1 & 1, "rollingL": flags >> 2 & 1, "rollingR": flags >> 3 & 1,
        "reverseFlip": flags >> 4 & 1, "seated": flags >> 5 & 1, "safetyBrake": flags >> 6 & 1, "torque": flags >> 7 & 1,
    }


INTERNALS_FIELDS = (("pidAccL", 10), ("pidAccR", 10), ("pidRateL", 10), ("pidRateR", 10), ("pidIntL", 100),
                    ("pidIntR", 100), ("speedLimit", 1000), ("userMax", 1000), ("filteredSpeed", 10000),
                    ("filteredTurn", 10000), ("sideForward", 10000), ("brakeShift", 1000), ("launchShift", 1000),
                    ("lateralShift", 1000), ("forwardLean", 1000), ("sideFwdCut", 1000), ("sideHeld", 1000),
                    ("sideResidual", 1000), ("reverseSteer", 10000), ("rollingFraction", 10000), ("bcSpeed", 1000),
                    ("bcAccel", 1000), ("bcLateral", 1000), ("bcLateralFiltered", 1000), ("wheelAccL", 1000),
                    ("wheelAccR", 1000))


def _internals(p):
    v = INTERNALS.unpack(p)
    d = {"time_ms": v[0]}
    for (name, scale), x in zip(INTERNALS_FIELDS, v[1:27]):
        d[name] = _f(x, scale)
    flags, state = v[27], v[28]
    for i, name in enumerate(("throwX", "throwY", "corrX", "corrY", "held")):
        d[name] = _f(v[29 + i], 1000)
    d["intentState"] = state
    d["copTotal"] = v[34]
    for bit, name in enumerate(("brakeValid", "brakeMoving", "intentOn", "calibrating", "copValid", "neutralKnown",
                                "bench", "vescJob")):
        d[name] = flags >> bit & 1
    return d


IMU_FIELDS = (("roll", 10000), ("pitch", 10000), ("yaw", 10000), ("accX", 2048), ("accY", 2048), ("accZ", 2048),
              ("gyroX", 16), ("gyroY", 16), ("gyroZ", 16), ("magX", 100), ("magY", 100), ("magZ", 100),
              ("q0", 30000), ("q1", 30000), ("q2", 30000), ("q3", 30000))


def _imu(p):
    v = IMU.unpack(p)
    d = {"time_ms": v[0], "side": "LR"[v[1] & 1], "fed": v[1] >> 1 & 1, "latency_ms": v[2], "mask": v[3]}
    for (name, scale), x in zip(IMU_FIELDS, v[4:]):
        d[name] = _f(x, scale)
    return d


# GET_VALUES / GET_VALUES_SELECTIVE fields in mask-bit order (src/vesc_decode.h): (names, format, scale).
VALUES_FIELDS = ((("tempFet",), ">h", 10), (("tempMotor",), ">h", 10), (("currentMotor",), ">i", 100),
                 (("currentIn",), ">i", 100), (("currentD",), ">i", 100), (("currentQ",), ">i", 100),
                 (("duty",), ">h", 1000), (("erpm",), ">i", 1), (("vin",), ">h", 10), (("ah",), ">i", 1e4),
                 (("ahCharged",), ">i", 1e4), (("wh",), ">i", 1e4), (("whCharged",), ">i", 1e4),
                 (("tach",), ">i", None), (("tachAbs",), ">i", None), (("fault",), ">B", None),
                 (("pidPos",), ">i", 1e6), (("controllerId",), ">B", None),
                 (("tempMos1", "tempMos2", "tempMos3"), ">hhh", 10), (("vd",), ">i", 1e3), (("vq",), ">i", 1e3),
                 (("status",), ">B", None))
VALUES_COLUMNS = [n for names, _, _ in VALUES_FIELDS for n in names]


def parse_values(reply):
    """A GET_VALUES (command 4) or GET_VALUES_SELECTIVE (50) reply -> {field: value}.
    Fields the mask leaves out, or a short reply does not reach, are absent."""
    if not reply:
        return {}
    if reply[0] == 50 and len(reply) >= 5:
        mask, at = struct.unpack_from(">I", reply, 1)[0], 5
    elif reply[0] == 4:
        mask, at = 0xFFFFFFFF, 1
    else:
        return {}
    out = {}
    for bit, (names, fmt, scale) in enumerate(VALUES_FIELDS):
        if not mask >> bit & 1:
            continue
        size = struct.calcsize(fmt)
        if at + size > len(reply):
            break
        for name, x in zip(names, struct.unpack_from(fmt, reply, at)):
            out[name] = x / scale if scale else x
        at += size
    if "erpm" in out:
        out["wheelRpm"] = out["erpm"] / ERPM_PER_WHEEL_RPM
    if "fault" in out:
        out["faultName"] = FAULTS[out["fault"]] if out["fault"] < len(FAULTS) else "UNKNOWN"
    return out


def _values(p):
    ms, side, latency = struct.unpack_from("<IBB", p)
    reply = bytes(p[6:])
    d = {"time_ms": ms, "side": "LR"[side & 1], "source": "selective" if side & 2 else "faultpoll",
         "latency_ms": latency, "length": len(reply), "command": reply[0] if reply else -1}
    d.update(parse_values(reply))
    return d


def _vstatus(p):
    ms, side, *rest = VSTATUS.unpack(p)
    ages, raw = rest[:6], rest[6]
    d = {"time_ms": ms, "side": "LR"[side & 1]}
    for i, a in enumerate(ages):
        d[f"age{i + 1}"] = a
    nan = math.nan

    def frame(i, fmt, names, scales):
        vals = struct.unpack_from(fmt, raw, 8 * i)
        for n, x, s in zip(names, vals, scales):
            d[n] = nan if ages[i] == 255 else (x / s if s else x)

    frame(0, ">ihh", ("erpm", "current", "duty"), (None, 10, 1000))
    frame(1, ">ii", ("ah", "ahCharged"), (1e4, 1e4))
    frame(2, ">ii", ("wh", "whCharged"), (1e4, 1e4))
    frame(3, ">hhhh", ("tempFet", "tempMotor", "currentIn", "pidPos"), (10, 10, 10, 50))
    frame(4, ">ih", ("tach", "vin"), (None, 10))
    frame(5, ">hhhh", ("adc1", "adc2", "adc3", "ppm"), (1000, 1000, 1000, 1000))
    d["wheelRpm"] = d["erpm"] / ERPM_PER_WHEEL_RPM
    return d


def _teensy(p):
    v = TEENSY.unpack(p)
    knob = lambda k: (k & 0x0F) + 1  # noqa: E731
    d = {"time_ms": v[0], "loops": v[1], "loopMaxUs": v[2], "ctrlMinMs": v[3], "ctrlMaxMs": v[4],
         "cpuC": _f(v[5], 10), "canRx": v[6], "canTxFail": v[7], "tec": v[8], "rec": v[9],
         "speedKnobRaw": v[10], "profileKnobRaw": v[11],
         "speedKnob": knob(v[12]), "speedKnobSettled": v[12] >> 4 & 1, "speedKnobFault": v[12] >> 5 & 1,
         "profileKnob": knob(v[13]), "profileKnobSettled": v[13] >> 4 & 1, "profileKnobFault": v[13] >> 5 & 1,
         "btnLean": v[14] & 1, "btnRemote": v[14] >> 1 & 1, "btnDisarm": v[14] >> 2 & 1, "btnCal": v[14] >> 3 & 1,
         "selected": MODES[v[15]] if v[15] < len(MODES) else f"MODE{v[15]}",
         "pendingProfile": v[16], "activeProfile": v[17], "battery": v[18] / 100, "userWeight": v[19],
         "btBytes": v[20], "btDroppedLines": v[21], "regenA": _f(v[22], 100)}
    for bit, name in enumerate(("seated", "safetyBrake", "bench", "btDump", "quiet", "vescJob")):
        d[name] = v[23] >> bit & 1
    return d


# kind -> (record type, payload size or None for variable, parser). Written to NAME.<kind>.csv.
EXTRA = {
    "ctrl": (REC_CTRL, CTRL.size, _ctrl),
    "internals": (REC_INTERNALS, INTERNALS.size, _internals),
    "imu": (REC_IMU, IMU.size, _imu),
    "values": (REC_VALUES, None, _values),
    "vstatus": (REC_VSTATUS, VSTATUS.size, _vstatus),
    "teensy": (REC_TEENSY, TEENSY.size, _teensy),
}
_BY_TYPE = {rec: (kind, size, parse) for kind, (rec, size, parse) in EXTRA.items()}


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
            elif kind in _BY_TYPE:
                name, size, parse = _BY_TYPE[kind]
                if (length == size) if size else length >= 6:
                    log.items.append((name, parse(body)))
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
    write_extra_csvs(log, os.path.splitext(path)[0])


def _cell(v):
    if isinstance(v, float):
        return "nan" if math.isnan(v) else f"{v:.6g}"
    return v


def write_extra_csvs(log, base):
    """The all-data records, one CSV per kind (NAME.ctrl.csv, NAME.imu.csv, ...), only
    for the kinds the log holds. Returns {kind: rows}."""
    written = {}
    for kind in EXTRA:
        rows = log.records(kind)
        if not rows:
            continue
        columns = list(rows[0])
        if kind == "values":  # replies differ in which fields they carry
            columns = ["time_ms", "side", "source", "latency_ms", "length", "command", *VALUES_COLUMNS, "wheelRpm",
                       "faultName"]
        with open(f"{base}.{kind}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(columns)
            for r in rows:
                w.writerow([_cell(r.get(c, "")) for c in columns])
        written[kind] = len(rows)
    return written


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
    extra = [f"{len(log.records(k))} {k}" for k in EXTRA if log.records(k)]
    if extra:
        text += "; all-data records: " + ", ".join(extra)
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
