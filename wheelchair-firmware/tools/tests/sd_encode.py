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
