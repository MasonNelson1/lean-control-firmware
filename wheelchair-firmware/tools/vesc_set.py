r"""Change the VESCs' settings over Bluetooth, through the Teensy (no USB, no VESC Tool).

    python -X utf8 tools\vesc_set.py show [field ...] [--live] [--log FILE]
    python -X utf8 tools\vesc_set.py set [--left|--right|--both] field=value ... [--yes]
    python -X utf8 tools\vesc_set.py snapshot
    python -X utf8 tools\vesc_set.py revert logs\vesc-snapshots\<time>.json [--left|--right|--both] [--yes]

Needs tools/chair_tap.py running (its bridge on ws://127.0.0.1:8766), like
chair_config.py. `show` reads the latest DBG VCONF dump from the tap log
(`--live` asks the VESCs instead). `set` and `revert` read the current values
live over CAN (never from the dump, which can lose a line on the radio), print
old -> new per side and write only with --yes. Before every write the tool saves
a snapshot of every allowlisted field on both sides to logs/vesc-snapshots/.

The Teensy (src/vesc_patch.h, src/vesc_apply.h) refuses unless the chair is in
DISARM with the safety brake off, both wheels under 3 RPM, both VESCs reporting
and no other VESC job or bench test running. It re-reads the live config and
writes only if every field still holds the value this tool read
(compare-and-swap), then reads it back and checks it. Every step is logged as a
DBG VWRITE line.

SET_MCCONF / SET_APPCONF STORE TO THE VESC'S FLASH: a change stays across power
cycles until it is changed back (`revert` a snapshot). Only the fields in ALLOW
can be written, within their bounds; motor parameters never.

The battery regen limit (l_in_current_min) is different from every other field:
the Teensy changes it on the VESCs while it runs, without storing it (pack
voltage, a trip fallback; src/regen_limit.h). So the value read live is the limit
in force right now, not what the VESC's flash holds. Two rules follow, both
enforced by the firmware (src/vesc_patch.h pinRegen):
  - every motor-config write stores the 8.5 A baseline in that field, whatever
    is live, and the Teensy puts the live limit back within a second;
  - `set l_in_current_min=-8.5` is the one value this tool can ask for, and it is
    always written, even when the live value already reads -8.5 (that is how the
    baseline gets into flash). What a VESC powers up with shows as fndL/fndR in
    DBG BATT (chair_status.py: "first read").
"""

import argparse
import datetime as dt
import json
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import chair_config as cc  # noqa: E402
import vesc_conf  # noqa: E402

LOG = os.path.join(HERE, "..", "logs", "live", "current.csv")
SNAPSHOTS = os.path.join(HERE, "..", "logs", "vesc-snapshots")

# Config-protocol commands (src/vesc_patch.h).
CMD_PATCH, CMD_STATUS, CMD_READ = 0x40, 0x41, 0x42
MAX_ENTRIES = 8
MAX_REQUEST = 104  # src/config/Protocol.h MaxRequestSize
# vescpatch::Result, in order.
RESULTS = ["ok", "running", "not-disarmed", "moving", "busy", "status-stale", "not-allowed", "out-of-bounds",
           "stale", "no-reply", "VERIFY-FAILED", "aborted", "bad-length", "safety-brake", "idle", "malformed", "regen-raised"]
OK, RUNNING = 0, 1
EXPLAIN = {
    "not-disarmed": "switch the chair to DISARM",
    "moving": "a wheel is turning (3 RPM or more); wait until both are still",
    "busy": "another VESC write/read or the bench test is running; try again in a few seconds",
    "status-stale": "a VESC isn't reporting on CAN (off, or a cable)",
    "not-allowed": "not an allowlisted field",
    "out-of-bounds": "the chair's bounds or cross-field rules refused the value",
    "stale": "the VESC changed since this tool read it; nothing written. Run the command again",
    "no-reply": "the VESC didn't answer; see the DBG VWRITE lines (show --live tells what it holds)",
    "VERIFY-FAILED": "the read-back differs from what was sent; check with show --live",
    "aborted": "the chair left DISARM or a wheel moved before the write; nothing written",
    "bad-length": "the VESC's config isn't the firmware 6.06 size; nothing written",
    "safety-brake": "the safety brake is holding the wheels (DISARM blinking); press DISARM first",
    "regen-raised": "not returned by firmware from 2026-12-02 on (a write always stores the baseline regen limit). "
                    "From older firmware: run chair_config.py set \"regen\" 3 first",
    "malformed": "the chair couldn't parse the request (firmware and tool out of step?)",
}
SIDES = ("L", "R")
SIDE_INDEX = {"L": 0, "R": 1}
# CAN ids, only for reading the DBG VCONF dumps (the Teensy addresses the VESCs by
# side from its own leftVesc/rightVesc settings). Set on the real chair: left = 2, right = 26.
IDS = {"L": 2, "R": 26}
KINDS = ("mcconf", "appconf")
KIND_INDEX = {"mcconf": 0, "appconf": 1}
SIZE = {"u8": 1, "uint16": 2, "int16": 2, "uint32": 4, "int32": 4, "float16": 2, "float32": 4, "float32_auto": 4}

# The writable fields: (config, low, high). Same table as src/vesc_patch.h allowlist()
# (tools/tests/test_vesc_set.py checks they agree). Values on 2026-11-22 in [brackets].
ALLOW = {
    # Speed PID (the VESC's ERPM loop that follows the Teensy's RPM commands).
    # kp/ki [0.004/0.004]: VESC Tool's defaults; 0.05 is >10x, well past where it rings. Never negative.
    "s_pid_kp": ("mcconf", 0.0, 0.05),
    "s_pid_ki": ("mcconf", 0.0, 0.05),
    # kd [0.0001]: derivative on noisy hall speed; 0.005 is 50x and already noisy.
    "s_pid_kd": ("mcconf", 0.0, 0.005),
    # kd_filter [0.2]: a low-pass constant, 0..1; 0 would freeze the D term.
    "s_pid_kd_filter": ("mcconf", 0.01, 1.0),
    # min_erpm [300 ≈ 5.2 wheel RPM; was 900]: below ~100 the hall speed is noise, above 1500
    # (≈ 26 wheel RPM) creeping speeds are lost. The stop-band guard assumes ±8 RPM.
    "s_pid_min_erpm": ("mcconf", 100.0, 1500.0),
    # allow_braking [1]: pinned to 1. 0 would stop the speed loop from braking at all
    # (leaning back no longer slows the chair; the stop-band guard brakes through this
    # loop). Charles/Claude 2026-12-01: listed so it can be read and restored, never cleared.
    "s_pid_allow_braking": ("mcconf", 1, 1),
    # ramp [25000 ERPM/s]: 0 would turn the ramp off (unlimited); 1000 is ~17 RPM/s, sluggish.
    "s_pid_ramp_erpms_s": ("mcconf", 1000.0, 50000.0),
    # Motor current limits [32.68 / -20 A]. Cross-field (RULES): l_current_max <= l_abs_current_max / 1.5
    # (where they sit now: 32.68 vs 49.03 left) and |l_current_min| <= l_abs_current_max / 2 (the 2x rule:
    # braking surges overshoot the setting; -32.68 A tripped ABS_OVER_CURRENT on the court 2026-11-22).
    "l_current_max": ("mcconf", 5.0, 40.0),
    # Braking below 10 A can't hold the chair on a ramp.
    "l_current_min": ("mcconf", -30.0, -10.0),
    # Battery current limits [30 / -3 A]. Discharge: not above today's 30 A until the battery's
    # protection board rating is known.
    "l_in_current_max": ("mcconf", 5.0, 30.0),
    # Regen: pinned to the -8.5 A baseline (src/drive_constants.h REGEN_LIMIT_BASELINE_A, the
    # limit the team settled on 2026-12-01; was -10..-1). It is the value a VESC powers up with.
    # The limit in force is the Teensy's business (voltage curve, trip fallback, the "regen"
    # setting) and never stored: see STORE_ALWAYS and the module docstring.
    "l_in_current_min": ("mcconf", -8.5, -8.5),
    # Hall -> sensorless interpolation [500 ERPM]: 100..2000 keeps it in the creep band.
    "foc_hall_interp_erpm": ("mcconf", 100.0, 2000.0),
    # appconf. timeout [250 ms; was 1000]: the VESC brakes if the Teensy goes quiet this long.
    # Below 100 a CAN hiccup would brake the chair; above 1000 a crashed Teensy coasts too long.
    "timeout_msec": ("appconf", 100, 1000),
    # [5 A; was 0]: brake current on that timeout. 0 would coast; 15 matches the safety brake.
    "timeout_brake_current": ("appconf", 2.0, 15.0),
    # CAN status rates [50 / 5 Hz]. Group 1 under 25 Hz starves the stop-band guard (needs STATUS_1
    # within 100 ms) and the bench test (200 ms); 100 Hz is the most the bus budget allows.
    "can_status_rate_1": ("appconf", 25, 100),
    "can_status_rate_2": ("appconf", 1, 50),
    # Which STATUS frames go in each group, bit 0..4 = STATUS_1..5 [15 / 16]. Group 1 must keep
    # bit 0 (STATUS_1 = wheel speed, every drive mode needs it; RULES). 31 = STATUS_1..5 at rate 1,
    # which puts the battery voltage (STATUS_5) at 50 Hz. STATUS_6 (bit 5, ADC) isn't decoded.
    "can_status_msgs_r1": ("appconf", 1, 31),
    "can_status_msgs_r2": ("appconf", 0, 31),
}
# Read with the current limits for the cross-field rules; never written.
RULE_FIELDS = {"mcconf": ["l_abs_current_max"], "appconf": []}
# Fields whose live value says nothing about flash, because the Teensy sets them in the VESC's
# RAM without storing: `set` always writes them, even when live already equals the new value.
STORE_ALWAYS = frozenset({"l_in_current_min"})


class Field:
    def __init__(self, name, kind, off, type_, scale, lo=None, hi=None):
        self.name, self.kind, self.off, self.type, self.scale, self.lo, self.hi = name, kind, off, type_, scale, lo, hi
        self.len = SIZE[type_]


def layout_fields():
    out = {}
    for kind in KINDS:
        off = 0
        for name, t, scale in vesc_conf.layout(kind):
            out[name] = Field(name, kind, off, t, scale)
            off += SIZE[t]
    return out


LAYOUT = layout_fields()


def field(name):
    f = LAYOUT.get(name)
    if f is None:
        raise SystemExit(f"unknown VESC field '{name}' (see `vesc_conf.py --all`)")
    if name in ALLOW:
        kind, lo, hi = ALLOW[name]
        assert kind == f.kind, name
        f.lo, f.hi = lo, hi
    return f


# ---------------------------------------------------------------- encodings (confgenerator_6_06.c / buffer.c)

def f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def f16_stable(n, scale):
    """True if the VESC keeps int16 n unchanged: buffer_get_float16 gives n/scale as a float and
    buffer_append_float16 writes back (int16_t)(value * scale), truncating, in float arithmetic."""
    q = f32(n / f32(scale))
    return int(f32(q * f32(scale))) == n


def encode(f, value):
    """(bytes, the value the VESC will hold). Raises ValueError for a value the type can't take."""
    t = f.type
    if t == "float32_auto":
        v = f32(float(value))
        if v != v or v in (float("inf"), float("-inf")):
            raise ValueError("enter a finite number")
        if abs(v) < 1.5e-38:
            v = 0.0  # buffer_append_float32_auto writes subnormals as 0
        # float32_auto is the IEEE single's bit pattern for normal numbers.
        return struct.pack(">f", v), v
    if t == "float16":
        ideal = float(value) * f.scale
        start = round(ideal)
        for n in sorted(range(start - 3, start + 4), key=lambda k: abs(k - ideal)):
            if -32768 <= n <= 32767 and f16_stable(n, f.scale):
                return struct.pack(">h", n), f32(n / f32(f.scale))
        raise ValueError("no stable float16 encoding near that value")
    fmt = {"u8": ">B", "uint16": ">H", "uint32": ">I", "int16": ">h", "int32": ">i"}[t]
    as_float = float(value)
    if not as_float.is_integer():
        raise ValueError("enter a whole number")
    try:
        return struct.pack(fmt, int(as_float)), int(as_float)
    except struct.error:
        raise ValueError("out of range for the field's type") from None


def decode(f, b):
    t = f.type
    if t == "u8":
        return b[0]
    if t == "float32_auto":
        return vesc_conf.f32_auto(bytes(b))
    if t == "float16":
        return struct.unpack(">h", bytes(b))[0] / f.scale
    if t == "float32":
        return struct.unpack(">i", bytes(b))[0] / f.scale
    return struct.unpack({"uint16": ">H", "int16": ">h", "uint32": ">I", "int32": ">i"}[t], bytes(b))[0]


def fmt(v):
    if isinstance(v, float):
        return f"{v:.6g}"
    return "?" if v is None else str(v)


def check_bounds(f, v):
    if not (f.lo <= v <= f.hi):
        raise ValueError(f"{f.name} = {fmt(v)} is outside {fmt(f.lo)} .. {fmt(f.hi)}")


def check_rules(kind, values):
    """Cross-field rules on the values the VESC would hold (same as vesc_patch.h checkTarget).
    values: name -> value for every changed field plus RULE_FIELDS."""
    if kind == "mcconf":
        abs_max = values.get("l_abs_current_max")
        if "l_current_max" in values and values["l_current_max"] * 1.5 > abs_max * 1.0001:
            raise ValueError(f"l_current_max {fmt(values['l_current_max'])} A is more than l_abs_current_max "
                             f"{fmt(abs_max)} A / 1.5 = {abs_max / 1.5:.2f} A")
        if "l_current_min" in values and -values["l_current_min"] * 2 > abs_max * 1.0001:
            raise ValueError(f"|l_current_min| {fmt(-values['l_current_min'])} A breaks the 2x rule: at most "
                             f"l_abs_current_max {fmt(abs_max)} A / 2 = {abs_max / 2:.2f} A")
    if kind == "appconf" and "can_status_msgs_r1" in values and not values["can_status_msgs_r1"] & 1:
        raise ValueError("can_status_msgs_r1 must keep bit 0 (STATUS_1: the wheel speed every drive mode uses)")


# ---------------------------------------------------------------- wire

def patch_body(side, kind, entries):
    """entries: (Field, expect bytes, new bytes)."""
    body = bytes([SIDE_INDEX[side], KIND_INDEX[kind], len(entries)])
    for f, old, new in entries:
        body += struct.pack("<HB", f.off, f.len) + bytes(old) + bytes(new)
    return body


def read_body(side, kind, fields):
    body = bytes([SIDE_INDEX[side], KIND_INDEX[kind], len(fields)])
    for f in fields:
        body += struct.pack("<HB", f.off, f.len)
    return body


def parse_status(r):
    st = dict(token=r.u8(), result=r.u8(), side=r.u8(), kind=r.u8(), entries=[])
    for _ in range(r.u8()):
        off, n = r.u16(), r.u8()
        if r.offset + n > len(r.data):
            raise ValueError("incomplete status reply")
        st["entries"].append((off, n, bytes(r.data[r.offset:r.offset + n])))
        r.offset += n
    r.done()
    return st


def result_name(code):
    return RESULTS[code] if code < len(RESULTS) else f"result {code}"


class Refused(Exception):
    def __init__(self, code, side, kind):
        name = result_name(code)
        super().__init__(f"{side} {kind}: {name}: {EXPLAIN.get(name, '')}".rstrip(": "))
        self.code = code


class Chair:
    def __init__(self, link, poll=0.25, timeout=15.0):
        self.link, self.poll, self.timeout = link, poll, timeout

    def status(self):
        try:
            return parse_status(self.link.request(CMD_STATUS, read_only=True))
        except cc.ChairError as e:
            if e.status == 3:  # Unknown: firmware without these commands (they change nothing there)
                raise cc.BridgeError("the chair's firmware doesn't know the VESC write commands "
                                     "(it predates charles/vesc-bt-write); nothing was sent") from None
            raise

    def job(self, command, side, kind, fields, body):
        """Starts a patch or read and polls until it ends; returns the final status.
        A lost reply to the start is checked against the status token, never blindly resent
        unless the token shows the chair never got it (the compare-and-swap would refuse a
        repeat anyway)."""
        want = (SIDE_INDEX[side], KIND_INDEX[kind], [(f.off, f.len) for f in fields])
        mine = lambda st: (st["side"], st["kind"], [(o, n) for o, n, _ in st["entries"]]) == want  # noqa: E731
        before = self.status()["token"]
        for attempt in range(3 if command == CMD_READ else 2):
            try:
                r = self.link.request(command, body, read_only=False, limit=MAX_REQUEST)
                code, token = r.u8(), r.u8()
            except cc.BridgeError:
                st = self.status()
                if st["token"] == before:
                    continue  # never arrived: safe to send again
                if not mine(st):
                    raise cc.BridgeError("lost the reply, and the chair's last job isn't this one; check the "
                                         "DBG VWRITE lines") from None
                code, token = RUNNING, st["token"]
            if code != RUNNING:
                raise Refused(code, side, kind)
            break
        else:
            raise cc.BridgeError("no reply from the chair after retries; nothing was started")
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            time.sleep(self.poll)
            st = self.status()
            if st["token"] != token or not mine(st):
                raise cc.BridgeError("another job replaced this one; check the DBG VWRITE lines")
            if st["result"] != RUNNING:
                return st
        raise cc.BridgeError(f"no result after {self.timeout:.0f} s; check the DBG VWRITE lines")

    def read(self, side, kind, fields):
        """Live bytes of each field, from a fresh GET on the VESC (8 fields per request)."""
        out = {}
        for i in range(0, len(fields), MAX_ENTRIES):
            chunk = fields[i:i + MAX_ENTRIES]
            st = self.job(CMD_READ, side, kind, chunk, read_body(side, kind, chunk))
            if st["result"] != OK:
                raise Refused(st["result"], side, kind)
            for f, (_, _, b) in zip(chunk, st["entries"]):
                out[f.name] = b
        return out

    def patch(self, side, kind, entries):
        return self.job(CMD_PATCH, side, kind, [f for f, _, _ in entries], patch_body(side, kind, entries))


# ---------------------------------------------------------------- dumps (show)

def dump_values(path, names):
    """{side: {name: value or None}} from the latest DBG VCONF dumps in the tap log.
    A field whose bytes a lost line left out is None."""
    bufs = vesc_conf.dumps(path)
    out = {}
    for side in SIDES:
        out[side] = {}
        for name in names:
            f = field(name)
            key = (IDS[side], 14 if f.kind == "mcconf" else 17)
            if key not in bufs:
                out[side][name] = None
                continue
            _, data, got = bufs[key]
            span = range(f.off + 1, f.off + 1 + f.len)  # data[0] is the command byte
            out[side][name] = decode(f, data[span.start:span.stop]) if all(i in got for i in span) else None
    return out


def dump_hex(path):
    bufs = vesc_conf.dumps(path) if os.path.exists(path) else {}
    out = {}
    for side in SIDES:
        for kind, cmd in (("mcconf", 14), ("appconf", 17)):
            b = bufs.get((IDS[side], cmd))
            out[f"{side}_{kind}"] = bytes(b[1][1:]).hex() if b and len(b[2]) == b[0] else None
    return out


# ---------------------------------------------------------------- commands

def sides_of(args):
    return ("L",) if args.left else ("R",) if args.right else SIDES


def default_fields():
    return list(ALLOW) + ["l_abs_current_max"]


def cmd_show(args):
    names = args.fields or default_fields()
    for n in names:
        field(n)
    if args.live:
        chair = Chair(cc.Link(args.host, args.port))
        values = {}
        for side in SIDES:
            values[side] = {}
            for kind in KINDS:
                fs = [field(n) for n in names if field(n).kind == kind]
                if fs:
                    raw = chair.read(side, kind, fs)
                    values[side].update({n: decode(field(n), b) for n, b in raw.items()})
        source = "live from both VESCs"
    else:
        if not os.path.exists(args.log):
            raise SystemExit(f"no tap log at {args.log}; is chair_tap.py running? (or use --live)")
        values = dump_values(args.log, names)
        source = f"latest DBG VCONF dump in {args.log} (? = not dumped yet or a lost line)"
    print(f"{'field':26s} {'left':>12s} {'right':>12s}  bounds")
    for n in names:
        f = field(n)
        bounds = f"{fmt(f.lo)} .. {fmt(f.hi)}" if n in ALLOW else "(read only)"
        l, r = values["L"].get(n), values["R"].get(n)
        mark = "  *differs" if l is not None and r is not None and l != r else ""
        if n in STORE_ALWAYS:
            mark += "  (live = the Teensy's limit in force, not what flash holds)"
        print(f"{n:26s} {fmt(l):>12s} {fmt(r):>12s}  {bounds}{mark}")
    print(f"\nSource: {source}.")
    return 0


def plan_changes(chair, wanted, store=frozenset()):
    """wanted: {side: {name: requested value}} -> list of (side, kind, [(Field, old, new, old_v, new_v)]).
    Reads every field live first; values equal to the live ones are dropped, except fields in
    `store` (STORE_ALWAYS fields named in a `set`): those are written regardless."""
    plan = []
    for side, changes in wanted.items():
        for kind in KINDS:
            names = [n for n in changes if field(n).kind == kind]
            if not names:
                continue
            fs = [field(n) for n in names] + [field(n) for n in RULE_FIELDS[kind]]
            live = chair.read(side, kind, fs)
            entries, after = [], {n: decode(field(n), live[n]) for n in RULE_FIELDS[kind]}
            for n in names:
                f = field(n)
                new, new_v = encode(f, changes[n])
                if new == live[n] and n not in store:
                    continue  # already holds it: nothing to check or write
                check_bounds(f, new_v)
                after[n] = new_v
                entries.append((f, live[n], new, decode(f, live[n]), new_v))
            check_rules(kind, after)
            if entries:
                plan.append((side, kind, entries))
    return plan


def show_plan(plan):
    for side, kind, entries in plan:
        for f, _, _, old_v, new_v in entries:
            note = "   (live -> stored; the Teensy keeps its live limit)" if f.name in STORE_ALWAYS else ""
            print(f"  {side} {f.name:26s} {fmt(old_v):>10s} -> {fmt(new_v)}{note}")
            if f.name == "s_pid_allow_braking" and new_v == 0:
                print("    WARNING: with s_pid_allow_braking = 0 the speed loop won't brake: "
                      "leaning back no longer slows the chair downhill.")


def take_snapshot(chair, log_path, why):
    snap = dict(time=dt.datetime.now().isoformat(timespec="seconds"), why=why,
                note="Allowlisted fields read live over CAN (tools/vesc_set.py). The *_dump entries are the "
                     "latest complete DBG VCONF dumps from the tap log, for reference (null = none complete).",
                sides={})
    for side in SIDES:
        fields = {}
        for kind in KINDS:
            fs = [field(n) for n in ALLOW if field(n).kind == kind]
            for n, b in chair.read(side, kind, fs).items():
                fields[n] = dict(hex=b.hex(), value=decode(field(n), b))
        snap["sides"][side] = dict(id=IDS[side], fields=fields)
    snap["dumps"] = dump_hex(log_path)
    os.makedirs(SNAPSHOTS, exist_ok=True)
    stem = os.path.join(SNAPSHOTS, dt.datetime.now().strftime("%Y-%m-%d-%H%M%S"))
    path, n = stem + ".json", 1
    while os.path.exists(path):  # never overwrite one (two in the same second)
        n += 1
        path = f"{stem}-{n}.json"
    with open(path, "w", encoding="utf-8") as f:
        json.dump(snap, f, indent=1)
    return path


def apply_plan(chair, plan, log_path, why):
    path = take_snapshot(chair, log_path, why)
    print(f"Snapshot of both sides before writing: {os.path.relpath(path)}")
    done = []
    for side, kind, entries in plan:
        try:
            st = chair.patch(side, kind, [(f, old, new) for f, old, new, _, _ in entries])
        except Refused as e:
            written = f" Already written: {', '.join(done)}." if done else " Nothing was written."
            print(f"REFUSED {e}.{written}", file=sys.stderr)
            return 3
        name = result_name(st["result"])
        back = {off: b for off, _, b in st["entries"]}
        readback = ", ".join(f"{f.name}={fmt(decode(f, back[f.off]))}" for f, *_ in entries)
        if st["result"] != OK:
            print(f"FAILED {side} {kind}: {name}: {EXPLAIN.get(name, '')}  VESC holds: {readback}", file=sys.stderr)
            print("Later changes were not sent. Revert with: "
                  f"python -X utf8 tools\\vesc_set.py revert {os.path.relpath(path)} --yes", file=sys.stderr)
            return 4
        print(f"{side} {kind}: written and verified (stored in the VESC's flash). Read back: {readback}")
        done.append(f"{side} {kind}")
    if any(kind == "mcconf" for _, kind, _ in plan):
        print("Stored regen limit (l_in_current_min): the -8.5 A baseline, as with every motor-config write. "
              "The Teensy puts its live limit back within a second (DBG BATT lim=).")
    return 0


def run_plan(args, chair, plan, why):
    if not plan:
        print("Nothing to change: the VESCs already hold these values.")
        return 0
    print("Live values -> new:")
    show_plan(plan)
    if not args.yes:
        print("\nDry run. Add --yes to write. SET_MCCONF/SET_APPCONF store to the VESC's flash; "
              "the change stays until reverted.")
        return 0
    return apply_plan(chair, plan, args.log, why)


def parse_assignments(items):
    out = {}
    for item in items:
        name, sep, raw = item.partition("=")
        name = name.strip()
        if not sep or not raw.strip():
            raise SystemExit(f"'{item}': use field=value")
        if name not in ALLOW:
            raise SystemExit(f"'{name}' is not writable here. Allowed: {', '.join(ALLOW)}")
        try:
            float(raw)
        except ValueError:
            raise SystemExit(f"{name}: '{raw}' is not a number") from None
        out[name] = raw.strip()
    return out


def cmd_set(args):
    changes = parse_assignments(args.assignments)
    # Bounds first, before touching the chair.
    for n, raw in changes.items():
        try:
            check_bounds(field(n), encode(field(n), raw)[1])
        except ValueError as e:
            raise SystemExit(f"{e}. Nothing was sent.")
    chair = Chair(cc.Link(args.host, args.port))
    try:
        plan = plan_changes(chair, {side: changes for side in sides_of(args)}, store=STORE_ALWAYS & set(changes))
    except ValueError as e:
        raise SystemExit(f"{e}. Nothing was sent.")
    return run_plan(args, chair, plan, "before set " + " ".join(args.assignments))


def cmd_snapshot(args):
    chair = Chair(cc.Link(args.host, args.port))
    path = take_snapshot(chair, args.log, "manual")
    print(f"Saved {os.path.relpath(path)}")
    return 0


def cmd_revert(args):
    with open(args.snapshot, encoding="utf-8") as f:
        snap = json.load(f)
    wanted = {}
    for side in sides_of(args):
        saved = snap["sides"][side]["fields"]
        # Exact bytes from the snapshot, given as the decoded value: encode() reproduces them
        # (float32_auto is exact; float16 snapshots hold stable values).
        wanted[side] = {n: repr(decode(field(n), bytes.fromhex(v["hex"]))) for n, v in saved.items() if n in ALLOW}
        # A snapshot holds the regen limit that was LIVE when it was taken (-3 A before 2026-12-02,
        # or whatever the Teensy had set). That is never put back: the stored value is the baseline.
        for n in STORE_ALWAYS & set(wanted[side]):
            f = field(n)
            v = float(wanted[side].pop(n))
            if not (f.lo <= v <= f.hi):
                print(f"  {side} {n}: the snapshot holds {fmt(v)}, the live limit of that moment; not reverted "
                      f"(the stored value stays {fmt(f.lo)}, the Teensy sets the live one).")
    chair = Chair(cc.Link(args.host, args.port))
    try:
        plan = plan_changes(chair, wanted)
    except ValueError as e:
        raise SystemExit(f"{e}. Nothing was sent.")
    return run_plan(args, chair, plan, f"before revert to {os.path.basename(args.snapshot)}")


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8")
        except (AttributeError, ValueError):
            pass
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--log", default=LOG, help="tap log for show and the snapshot's dumps")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("show", help="both sides' values (from the tap log's dump; --live asks the VESCs)")
    p.add_argument("fields", nargs="*")
    p.add_argument("--live", action="store_true")
    p.set_defaults(run=cmd_show)

    def sides(p):
        g = p.add_mutually_exclusive_group()
        g.add_argument("--left", action="store_true")
        g.add_argument("--right", action="store_true")
        g.add_argument("--both", action="store_true", help="the default")
        p.add_argument("--yes", action="store_true", help="really write (otherwise a dry run)")

    p = sub.add_parser("set", help="field=value ... (allowlisted fields only)")
    p.add_argument("assignments", nargs="+")
    sides(p)
    p.set_defaults(run=cmd_set)
    p = sub.add_parser("snapshot", help="save both sides' allowlisted fields to logs/vesc-snapshots/")
    p.set_defaults(run=cmd_snapshot)
    p = sub.add_parser("revert", help="write back every allowlisted field that differs from a snapshot")
    p.add_argument("snapshot")
    sides(p)
    p.set_defaults(run=cmd_revert)
    args = ap.parse_args(argv)
    try:
        return args.run(args)
    except Refused as e:
        print(f"REFUSED {e}. Nothing was written.", file=sys.stderr)
        return 3
    except (cc.BridgeError, cc.ChairError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
