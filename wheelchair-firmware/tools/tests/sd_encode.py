"""A small encoder for SD card log files, mirroring src/sd_log.h, so the laptop
tools can be tested without a chair. test_sd_log.py checks it byte for byte
against the firmware's own code (tools/tests/sd_emit.cpp) when a compiler is there.
"""
import math
import struct
import zlib

SECTOR = 512
PAYLOAD_MAX = 496
FLAG_GUARD_L, FLAG_GUARD_R, FLAG_SEATED, FLAG_SAFETY_BRAKE, FLAG_STOPPED, FLAG_RPM_DRIVE = 1, 2, 4, 8, 16, 32
NAN = math.nan


def _scaled(value, per_unit):
    """sdlog::scaled: nan -> -32768, ends stick, halves round away from zero (lround)."""
    if math.isnan(value):
        return -32768
    v = value * per_unit
    if v >= 32767:
        return 32767
    if v <= -32767:
        return -32767
    return int(math.copysign(math.floor(abs(v) + 0.5), v))


def _volts(v):
    return 0 if not v > 0 else 65535 if v >= 655.35 else int(math.floor(v * 100 + 0.5))


def _fraction(v):
    return 0 if not v > 0 else 255 if v >= 1 else int(math.floor(v * 255 + 0.5))


def sample(ms, mode=2, flags=0, ageL=255, ageR=255, speed=0.0, turn=0.0, targetL=0.0, targetR=0.0, sentL=0.0,
           sentR=0.0, rpmL=0.0, rpmR=0.0, motorL=0.0, motorR=0.0, batteryL=0.0, batteryR=0.0, vinL=0.0, vinR=0.0,
           dutyL=0.0, dutyR=0.0, copX=NAN, copY=NAN, copDx=NAN, copDy=NAN, raw=(0, 0, 0, 0), yawL=NAN, yawR=NAN,
           pivot=0.0, brakeLevel=0.0):
    payload = struct.pack(
        "<IBBBB12hHH2h4h4H2hBB", ms, mode, flags, min(ageL, 255), min(ageR, 255),
        _scaled(speed * 100, 100), _scaled(turn * 100, 100),
        *[_scaled(v, 100) for v in (targetL, targetR, sentL, sentR, rpmL, rpmR, motorL, motorR, batteryL, batteryR)],
        _volts(vinL), _volts(vinR), _scaled(dutyL, 10000), _scaled(dutyR, 10000),
        *[_scaled(v, 1000) for v in (copX, copY, copDx, copDy)], *raw,
        _scaled(yawL, 1000), _scaled(yawR, 1000), _fraction(pivot), _fraction(brakeLevel))
    return bytes([1, len(payload)]) + payload


def _i16(value, per_unit):
    return struct.pack("<h", _scaled(value, per_unit))


def ctrl(ms, mode=0, flags=0, typeL=15, typeR=15, countL=0, countR=0, cmdL=0, cmdR=0, speed=0.0, turn=0.0,
         rpm=(0.0,) * 6, raw=(0, 0, 0, 0)):
    """sdlog::encodeCtrl. rpm = targetL, targetR, sentL, sentR, pidL, pidR."""
    payload = (struct.pack("<IBBBBii", ms, mode, flags, (typeL & 15) | (typeR << 4), min(countL, 15) | min(countR, 15) << 4,
                           cmdL, cmdR) + _i16(speed, 10000) + _i16(turn, 10000)
               + b"".join(_i16(v, 100) for v in rpm) + struct.pack("<4H", *raw))
    return bytes([4, len(payload)]) + payload


INTERNALS_SCALES = (10, 10, 10, 10, 100, 100, 1000, 1000, 10000, 10000, 10000, 1000, 1000, 1000, 1000, 1000, 1000,
                    1000, 10000, 10000, 1000, 1000, 1000, 1000, 1000, 1000)


def internals(ms, values=(0.0,) * 26, flags=0, intent_state=0, intent=(NAN,) * 5, cop_total=0.0):
    """sdlog::encodeInternals. values in sd_decode.INTERNALS_FIELDS order."""
    total = 0 if not cop_total > 0 else 65535 if cop_total >= 65535 else int(math.floor(cop_total + 0.5))
    payload = (struct.pack("<I", ms) + b"".join(_i16(v, s) for v, s in zip(values, INTERNALS_SCALES))
               + struct.pack("<BB", flags, intent_state) + b"".join(_i16(v, 1000) for v in intent)
               + struct.pack("<H", total))
    return bytes([5, len(payload)]) + payload


IMU_SCALES = (10000,) * 3 + (2048,) * 3 + (16,) * 3 + (100,) * 3 + (30000,) * 4


def imu(ms, side=0, fed=False, latency=255, mask=0xFFFF, values=(0.0,) * 16):
    """sdlog::encodeImu. values: roll pitch yaw, acc xyz, gyro xyz, mag xyz, q0-q3."""
    payload = struct.pack("<IBBH", ms, (side & 1) | (2 if fed else 0), latency, mask) + b"".join(
        _i16(v if mask >> b & 1 else NAN, s) for b, (v, s) in enumerate(zip(values, IMU_SCALES)))
    return bytes([6, len(payload)]) + payload


def values(ms, side, selective, latency, reply):
    """sdlog::encodeValues."""
    reply = bytes(reply[:80])
    payload = struct.pack("<IBB", ms, (side & 1) | (2 if selective else 0), latency) + reply
    return bytes([7, len(payload)]) + payload


def vstatus(ms, side, ages, raw):
    """sdlog::encodeVescFrames. raw: six 8-byte payloads."""
    payload = struct.pack("<IB6B", ms, side, *ages) + b"".join(bytes(r).ljust(8, b"\0")[:8] for r in raw)
    return bytes([8, len(payload)]) + payload


def teensy(ms, loops=0, loop_max_us=0, ctrl_min=0, ctrl_max=0, cpu_c=NAN, can_rx=0, can_tx_fail=0, tec=0, rec=0,
           knob_raw=(0, 0), knobs=(0, 0), buttons=0, selected=0, pending=0, active=0, battery=0.0, user_weight=0,
           bt_bytes=0, bt_dropped=0, regen=NAN, flags=0):
    """sdlog::encodeTeensy."""
    payload = (struct.pack("<IHHBB", ms, min(loops, 65535), min(loop_max_us, 65535), min(ctrl_min, 255),
                           min(ctrl_max, 255)) + _i16(cpu_c, 10)
               + struct.pack("<IIBBHHBBBBBBHHII", can_rx, can_tx_fail, tec, rec, *knob_raw, *knobs, buttons, selected,
                             pending, active, _volts(battery), user_weight, bt_bytes, bt_dropped)
               + _i16(regen, 100) + struct.pack("<B", flags))
    return bytes([9, len(payload)]) + payload


def text(ms, line):
    body = line.rstrip("\r\n").encode("utf-8")[:251]
    return bytes([2, 4 + len(body)]) + struct.pack("<I", ms) + body


def drop(records, dropped_bytes):
    return bytes([3, 8]) + struct.pack("<II", records, dropped_bytes)


def file_header(stamp=0x0BADF00D, number=7, boot=None, part=0):
    head = b"LEANSDL1" + struct.pack("<HHIIIHH", 1, SECTOR, stamp, number, number if boot is None else boot, part, 62)
    head = head.ljust(SECTOR - 4, b"\0")
    return head + struct.pack("<I", zlib.crc32(head))


def data_sector(payload, number, index):
    body = struct.pack("<HHII", 0x4453, len(payload), number, index) + payload.ljust(PAYLOAD_MAX, b"\0")
    return body + struct.pack("<I", zlib.crc32(body))


def build(records, stamp=0x0BADF00D, number=7, boot=None, part=0):
    """A whole file: the header, then the records packed as the firmware packs
    them when the ring is emptied in one go (as many whole records as fit)."""
    out = [file_header(stamp, number, boot, part)]
    payload = b""
    for r in records:
        if len(payload) + len(r) > PAYLOAD_MAX:
            out.append(data_sector(payload, number, len(out)))
            payload = b""
        payload += r
    if payload:
        out.append(data_sector(payload, number, len(out)))
    return b"".join(out)
