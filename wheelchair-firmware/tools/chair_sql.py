r"""Ask questions of a chair telemetry log in SQL instead of reading raw rows.

    python -X utf8 tools\chair_sql.py "SELECT ..."                 # live tap (logs/live/current.csv)
    python -X utf8 tools\chair_sql.py --file logs/live/X.csv "SELECT ..."
    python -X utf8 tools\chair_sql.py --schema                     # tables and columns
    python -X utf8 tools\chair_sql.py --trend 5                    # 5-second buckets of the main signals

Tables (SQLite, in memory, rebuilt on every call):
  t      one row per telemetry sample: s (seconds since log start), host_time,
         time_ms, F, B, L, R, total, userWeight, speed, turn, *TargetRPM,
         (F/B/L/R are channels. PLUS layout: front/back/left/right, after floors and gains.
          CORNER layout: front-left/back-left/back-right/front-right force above the empty plate.)
         *SmoothedRPM, *ActualRPM, *BoostCurrent, stopped, mode
  msg    firmware text lines: s, host_time, kind (first word; CORRUPT = row damaged on the radio link), text
  sens   parsed 'DBG SENSORS' lines: s, rawF, rawB, rawL, rawR, floorF..floorR,
         W, seatLoad, seated, calibrated, calActive, railed, layout (PLUS/CORNER)
  corner 1 Hz 'DBG CORNER' lines (corner layout), inches: neutralX/Y, passiveX/Y (relaxed
         posture), deadL/R/B/F (box with no output), fullL/R/B/F (full-lean box), reachCal,
         emptyF/B/L/R (baseline in use), autoZero (1 = set by the empty-seat zero). NULL = nan
  raw    20 Hz 'DBG R' lines: s, host_time, time_ms, F, B, L, R (raw ADC counts; zero force ≈ 372)
  cop    20 Hz 'DBG COP' lines (corner layout): s, host_time, time_ms, x, y (centre of pressure,
         inches, x right / y forward), dx, dy (from the calibrated neutral; NULL before), total
  blc    20 Hz 'DBG BLC' lines (braking lean compensation; LEAN, corner layout, only while rolling):
         s, host_time, time_ms, a (m/s² from the wheel speeds, negative = slowing), shift (inches
         taken off the CoP's y), y (CoP y as measured), yc (y the lean command used = y - shift),
         alat (lateral acceleration, m/s², forward speed x yaw rate from the wheel speeds and an
         ESTIMATED 0.60 m track width; positive = toward the rider's left, which throws the body
         right, toward +x), x (CoP x as measured, inches, positive right), level (0..1, how hard
         the chair is braking; the turn is scaled by 1 - "Braking turn fade" x level).
         alat/x/level are NULL on firmware before 2026-12-01 late evening
  vesc   1 Hz 'DBG VESC' per VESC, from the CAN status frames: s, id, age (ms since any status
         frame, -1 never), frames, erpm, current, duty, fetC, vin, motC, iin (input current),
         ipk/iinpk (largest motor/input current since the previous line, signed), ah/ahc, wh/whc
         (used/charged since VESC boot), tach, pid, age1..age5 (ms since STATUS_1..5, -1 never), side (L/R).
         Lines from older firmware fill only id..vin.
  vval   1 Hz 'DBG VVAL' per VESC, from COMM_GET_VALUES: id, age (ms since the reply, -1 none),
         fault (code now), fetC, motC, imot/iin/curD/curQ (means since the previous poll), duty, erpm,
         vin, ah, ahc, wh, whc, tach, tachAbs, pid, mos1..3, voltD, voltQ, st (bit0 timeout, bit1 kill),
         faults (episodes since boot), lastFault, asked, replies, lost, lat (slowest reply, ms), side
  vfault 'DBG VFAULT', one per fault change: id, code, name (NONE = cleared), time_ms, imot, iin,
         erpm, duty, vin, fetC, n (episodes on that VESC since boot), side
  motor  20 Hz 'DBG M': time_ms, curL/R (motor A), dutyL/R, iinL/R (input A), pidL/R (smoother RPM
         before the clamp to measured ± MAX_RPM_COMMAND_DIFF), accL/R, rateL/R (RPM/s), intL/R,
         lim (slewed speed cap, m/s), vinL/R (battery voltage from STATUS_5, the highest since the
         previous line; NULL from older firmware). Battery current is iinL/R.
  sys   1 Hz 'DBG SYS': up (s), loops, loopMax (us), ctrlMin/ctrlMax (control tick spacing, ms),
         cpuC, canRx, canTxFail, tec, rec, btBytes, btLines, dropBytes, dropLines (Bluetooth,
         since boot), btFree (least TX space this second), cfg (config reply bytes)
  io     1 Hz 'DBG IO': spdPos, spdRaw, spdState, profPos, profRaw, profState (S settled,
         F fault, - settling), btnLean, btnRemote, btnDisarm, btnCal (1 = held), pend, act
         (profile slots, 0 none), sel, cur (modes), seated. Button lines since boot (firmware
         2026-12-01+, NULL before), per line Lean/Remote/Disarm/Cal: gl* glitches, glMax* longest
         glitch (us), pr* qualified presses, bn* bounce pulses, bd* pulses with no DBG BTN line;
         btnLost (pulses lost before the loop saw them, all lines). Older glE/glL are not parsed.
  btn    'DBG BTN', one per LOW pulse on a button line (at most ~20/s): time_ms (pulse start),
         src (lean/remote/disarm/cal), us (LOW duration), q (1 = the qualified press itself),
         k (p press, b bounce, g glitch), mode, imL/imR (motor A), iinL/iinR (battery A),
         rpmL/rpmR, vin: what the chair was doing when the pulse started
  evt    'DBG EVT' events: time_ms, kind (btn, select, mode, rail-disarm, cop-jump, cal-press,
         cal-end, profile, settings, regen-trip, regen-reset, regen-limit (the regen limit in force
         changed: lim= was= base= why=), regen-correct (a VESC found holding something else was
         brought to it: id= found= to=)), detail
  batt   1 Hz 'DBG BATT' (battery regen limit): lim (regen limit per side in force, A), rbL/rbR
         (l_in_current_min read back, A, -1 none), iinMinL/R (most negative battery current this
         second = peak regen, A), vinMaxL/R (highest input voltage this second), vmin2s (trip
         reference: bus minimum over the last 2 s at rest or in regen, discharge sag excluded),
         trips (suspected protection trips since boot). Firmware from 2026-12-02 (NULL before):
         base (the baseline, 8.5 A), setting (the "Regen limit per side" setting: the ceiling),
         curve (what the pack's resting voltage allows, A, -1 not known yet), vrest (resting
         voltage, V, 0 not known yet), ok (1 = both VESCs read back holding lim), why (what limits
         it: base, setting, voltage, trip, vesc-low, verify-failed, no-readback, no-voltage),
         wait (what a raise is waiting for, - nothing), fndL/fndR (what each VESC held when first
         read after power-up or after it went silent: its flash value if it had just powered up).
         Rise per amp in a stop: (MAX(vinMaxL, vinMaxR) - vrest) / -MIN(iinMinL, iinMinR)
  imu    'DBG IMU' (firmware 2026-12-02+), one row per VESC IMU reading, 5 a second per VESC (10 with
         the "VESC IMU log" setting at 10 HZ): time_ms (when the Teensy got it), side (L/R), ax, ay,
         az (acceleration, g: a VESC lying flat and still reads 0, 0, 1), gx, gy, gz (turn rate,
         deg/s), roll, pitch (the VESC's own attitude estimate, deg). Each VESC's OWN axes: they are
         mounted differently and nothing is rotated, so compare L and R only after working out each
         one's orientation (imuref refL*/refR* is its gravity direction when the chair stands level).
         The line itself carries whole numbers (mg, 0.1 deg/s, 0.1 deg); this table holds g, deg/s, deg
  imuref 1 Hz 'DBG IMUREF': refL*/refR* (level reference, unit gravity in the VESC's frame; 0 = none),
         errL/R (AHRS vs accelerometer, deg), accL/R (|accel|, g),
         gyroL/R (|gyro|, deg/s), capL/R (s since the level capture, -1 none), asked/replies/lost
         per side (GET_IMU_DATA polls), latL/R (slowest reply this second, ms), trips (flips detected
         since boot), tL/tR (tilt from the level now, deg, -1 = no level), tmaxL/R and rmaxL/R (largest
         tilt, deg, and tilt rate, deg/s, since the previous line), stL/stR (o usable, n no level yet,
         s stale, x AHRS suspect, z IMU switched off in the VESC: all zeros)
  The flip detector only logs (FLIP_STOP_ENABLED false). Its events are in evt: would-disarm (detail
  why=flip tilt= rate= src= trig= tL= tR= rL= rR= mode=), imu-level, imu-state, imu-disagree.
Output is capped at 80 rows; aggregate with GROUP BY CAST(s/N AS INT) for trends.
"""

import argparse
import csv
import datetime as dt
import os
import re
import sqlite3

LIVE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs", "live", "current.csv")
SENS = re.compile(r"DBG SENSORS raw=(-?\d+)/(-?\d+)/(-?\d+)/(-?\d+) floors=(-?\d+)/(-?\d+)/(-?\d+)/(-?\d+) "
                  r"W=(-?\d+) seatLoad=(-?\d+) seated=(\d) calibrated=(\d) calActive=(\d)(?: railed=(\d))?"
                  r"(?: layout=(\w+))?")
CORNER = re.compile(r"^DBG CORNER neutral=(\S+)/(\S+) passive=(\S+)/(\S+) dead=(\S+)/(\S+)/(\S+)/(\S+) "
                    r"full=(\S+)/(\S+)/(\S+)/(\S+) reachCal=(\d) empty=(\d+)/(\d+)/(\d+)/(\d+) auto=(\d)$")
RAWR = re.compile(r"^DBG R (\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+)$")
COP = re.compile(r"^DBG COP (\d+) (\S+) (\S+) (\S+) (\S+) (\S+)$")
BLC = re.compile(r"^DBG BLC (\d+) (\S+) (\S+) (\S+) (\S+)(?: (\S+) (\S+) (\S+))?$")  # alat x level: newer firmware
MOTOR = re.compile(r"^DBG M (\d+)" + r" (\S+)" * 15 + r"(?: (\S+) (\S+))?$")  # vinL vinR: newer firmware
# DBG IMU <ms> <L|R> ax ay az (mg) gx gy gz (0.1 deg/s) roll pitch (0.1 deg): src/main.cpp publishImuRaw.
IMU = re.compile(r"^DBG IMU (\d+) ([LR])" + r" (-?\d+)" * 8 + r"$")
IMU_SCALE = (1e-3, 1e-3, 1e-3, 0.1, 0.1, 0.1, 0.1, 0.1)
EVT = re.compile(r"^DBG EVT (\d+) (\S+) ?(.*)$")


def slash(n):
    return lambda v: v.split("/") if len(v.split("/")) == n else None


def buttons(v):
    return list(v) if len(v) == 4 and set(v) <= {"0", "1"} else None


# key=value lines: table, then (key, columns, splitter); the first `need` keys must be present
# (older firmware sends fewer), the rest are NULL when missing.
KV = {
    "DBG VESC ": ("vesc", 8, [
        ("id", ["id"]), ("age", ["age"]), ("frames", ["frames"]), ("erpm", ["erpm"]), ("current", ["current"]),
        ("duty", ["duty"]), ("fetC", ["fetC"]), ("vin", ["vin"]), ("motC", ["motC"]), ("iin", ["iin"]),
        ("ipk", ["ipk"]), ("iinpk", ["iinpk"]), ("ah", ["ah", "ahc"], slash(2)), ("wh", ["wh", "whc"], slash(2)),
        ("tach", ["tach"]), ("pid", ["pid"]), ("ages", ["age1", "age2", "age3", "age4", "age5"], slash(5)),
        ("side", ["side"])]),
    "DBG VVAL ": ("vval", 2, [
        ("id", ["id"]), ("age", ["age"]), ("fault", ["fault"]), ("fetC", ["fetC"]), ("motC", ["motC"]),
        ("imot", ["imot"]), ("iin", ["iin"]), ("iD", ["curD"]), ("iQ", ["curQ"]), ("duty", ["duty"]), ("erpm", ["erpm"]),
        ("vin", ["vin"]), ("ah", ["ah", "ahc"], slash(2)), ("wh", ["wh", "whc"], slash(2)),
        ("tach", ["tach", "tachAbs"], slash(2)), ("pid", ["pid"]), ("mos", ["mos1", "mos2", "mos3"], slash(3)),
        ("vD", ["voltD"]), ("vQ", ["voltQ"]), ("st", ["st"]), ("faults", ["faults"]), ("last", ["lastFault"]),
        ("n", ["asked", "replies", "lost"], slash(3)), ("lat", ["lat"]), ("side", ["side"])]),
    "DBG VFAULT ": ("vfault", 3, [
        ("id", ["id"]), ("code", ["code"]), ("name", ["name"]), ("ms", ["time_ms"]), ("imot", ["imot"]),
        ("iin", ["iin"]), ("erpm", ["erpm"]), ("duty", ["duty"]), ("vin", ["vin"]), ("fetC", ["fetC"]), ("n", ["n"]),
        ("side", ["side"])]),
    "DBG SYS ": ("sys", 16, [
        ("up", ["up"]), ("loops", ["loops"]), ("loopMax", ["loopMax"]), ("ctrl", ["ctrlMin", "ctrlMax"], slash(2)),
        ("cpuC", ["cpuC"]), ("canRx", ["canRx"]), ("canTxFail", ["canTxFail"]), ("tec", ["tec"]), ("rec", ["rec"]),
        ("bt", ["btBytes", "btLines"], slash(2)), ("drop", ["dropBytes", "dropLines"], slash(2)),
        ("btFree", ["btFree"]), ("cfg", ["cfg"])]),
    "DBG BATT ": ("batt", 9, [
        ("lim", ["lim"]), ("rbL", ["rbL"]), ("rbR", ["rbR"]), ("iinMinL", ["iinMinL"]), ("iinMinR", ["iinMinR"]),
        ("vinMaxL", ["vinMaxL"]), ("vinMaxR", ["vinMaxR"]), ("vmin2s", ["vmin2s"]), ("trips", ["trips"]),
        ("base", ["base"]), ("set", ["setting"]), ("curve", ["curve"]), ("vrest", ["vrest"]), ("ok", ["ok"]),
        ("why", ["why"]), ("wait", ["wait"]), ("fndL", ["fndL"]), ("fndR", ["fndR"])]),
    "DBG IO ": ("io", 8, [
        ("spd", ["spdPos", "spdRaw", "spdState"], slash(3)), ("prof", ["profPos", "profRaw", "profState"], slash(3)),
        ("btn", ["btnLean", "btnRemote", "btnDisarm", "btnCal"], buttons), ("pend", ["pend"]), ("act", ["act"]),
        ("sel", ["sel"]), ("cur", ["cur"]), ("seated", ["seated"]),
        ("gl", ["glLean", "glRemote", "glDisarm", "glCal"], slash(4)),
        ("glMaxUs", ["glMaxLean", "glMaxRemote", "glMaxDisarm", "glMaxCal"], slash(4)),
        ("pr", ["prLean", "prRemote", "prDisarm", "prCal"], slash(4)),
        ("bn", ["bnLean", "bnRemote", "bnDisarm", "bnCal"], slash(4)),
        ("bd", ["bdLean", "bdRemote", "bdDisarm", "bdCal"], slash(4)), ("bl", ["btnLost"])]),
    "DBG BTN ": ("btn", 3, [
        ("src", ["src"]), ("us", ["us"]), ("q", ["q"]), ("k", ["k"]), ("mode", ["mode"]), ("imL", ["imL"]),
        ("imR", ["imR"]), ("iinL", ["iinL"]), ("iinR", ["iinR"]), ("rpmL", ["rpmL"]), ("rpmR", ["rpmR"]),
        ("vin", ["vin"])]),
    "DBG IMUREF ": ("imuref", 2, [
        ("L", ["refLx", "refLy", "refLz"], slash(3)), ("R", ["refRx", "refRy", "refRz"], slash(3)),
        ("eL", ["errL"]), ("eR", ["errR"]), ("aL", ["accL"]), ("aR", ["accR"]), ("gL", ["gyroL"]), ("gR", ["gyroR"]),
        ("capL", ["capL"]), ("capR", ["capR"]), ("nL", ["askedL", "repliesL", "lostL"], slash(3)),
        ("nR", ["askedR", "repliesR", "lostR"], slash(3)), ("latL", ["latL"]), ("latR", ["latR"]),
        ("trips", ["trips"]), ("t", ["tL", "tR"], slash(2)), ("tm", ["tmaxL", "tmaxR"], slash(2)),
        ("rm", ["rmaxL", "rmaxR"], slash(2)), ("st", ["stL", "stR"], lambda v: list(v) if len(v) == 2 else None)]),
}
# These lines carry the firmware ms as their first word: a time_ms column first.
TIMED = {"DBG BTN "}


def kv_row(text, need, spec):
    """Values for a key=value line, or None when it is garbled (a required key missing,
    a value with the wrong shape, or a key that appears twice: two lines run together)."""
    pairs = [t.split("=", 1) for t in text.split()[2:] if "=" in t]
    tokens = dict(pairs)
    if len(tokens) != len(pairs):
        return None
    row = []
    for i, (key, cols, *split) in enumerate(spec):
        if key not in tokens:
            if i < need:
                return None
            row += [None] * len(cols)
            continue
        parts = split[0](tokens[key]) if split else [tokens[key]]
        if parts is None or "" in parts:
            return None
        row += [num(p) for p in parts]
    return row


def secs(stamp):
    t = dt.datetime.strptime(stamp, "%H:%M:%S.%f")
    return t.hour * 3600 + t.minute * 60 + t.second + t.microsecond / 1e6


def num(x):
    try:
        v = float(x)
        return None if v != v else v
    except ValueError:
        return x


def load(path):
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        return load_lines(f)


def load_lines(lines):
    """load() for tap-log lines already in memory (header first), e.g. a tail cut by chair_status.py."""
    db = sqlite3.connect(":memory:")
    reader = csv.reader(lines)
    header = next(reader)
    cols = ["s"] + header
    db.execute(f"CREATE TABLE t ({', '.join(cols)})")
    db.execute("CREATE TABLE msg (s, host_time, kind, text)")
    db.execute("CREATE TABLE sens (s, host_time, rawF, rawB, rawL, rawR, floorF, floorB, floorL, floorR, "
               "W, seatLoad, seated, calibrated, calActive, railed, layout)")
    db.execute("CREATE TABLE corner (s, host_time, neutralX, neutralY, passiveX, passiveY, deadL, deadR, deadB, deadF, "
               "fullL, fullR, fullB, fullF, reachCal, emptyF, emptyB, emptyL, emptyR, autoZero)")
    db.execute("CREATE TABLE raw (s, host_time, time_ms, F, B, L, R)")
    db.execute("CREATE TABLE cop (s, host_time, time_ms, x, y, dx, dy, total)")
    db.execute("CREATE TABLE blc (s, host_time, time_ms, a, shift, y, yc, alat, x, level)")
    db.execute("CREATE TABLE motor (s, host_time, time_ms, curL, curR, dutyL, dutyR, iinL, iinR, pidL, pidR, "
               "accL, accR, rateL, rateR, intL, intR, lim, vinL, vinR)")
    db.execute("CREATE TABLE evt (s, host_time, time_ms, kind, detail)")
    db.execute("CREATE TABLE imu (s, host_time, time_ms, side, ax, ay, az, gx, gy, gz, roll, pitch)")
    for prefix, (table, _, spec) in KV.items():
        names = (["time_ms"] if prefix in TIMED else []) + [c for item in spec for c in item[1]]
        db.execute(f"CREATE TABLE {table} (s, host_time, {', '.join(names)})")
    t0 = None
    for r in reader:
        if not r:
            continue
        s = secs(r[0])
        t0 = s if t0 is None else t0
        s = round(s - t0 if s >= t0 else s + 86400 - t0, 3)
        if len(r) == len(header):
            db.execute(f"INSERT INTO t VALUES ({','.join('?' * len(cols))})",
                       [s, r[0]] + [num(x) for x in r[1:]])
            continue
        text = ",".join(r[1:]).strip()
        m = RAWR.match(text)
        if m:
            db.execute("INSERT INTO raw VALUES (?,?,?,?,?,?,?)", [s, r[0]] + [int(g) for g in m.groups()])
            continue
        m = COP.match(text)
        if m:
            db.execute("INSERT INTO cop VALUES (?,?,?,?,?,?,?,?)", [s, r[0]] + [num(g) for g in m.groups()])
            continue
        m = BLC.match(text)
        if m:
            db.execute("INSERT INTO blc VALUES (?,?,?,?,?,?,?,?,?,?)",
                       [s, r[0]] + [None if g is None else num(g) for g in m.groups()])
            continue
        m = CORNER.match(text)
        if m:
            db.execute(f"INSERT INTO corner VALUES ({','.join('?' * 20)})", [s, r[0]] + [num(g) for g in m.groups()])
            continue
        m = IMU.match(text)
        if m:
            vals = [round(int(g) * k, 4) for g, k in zip(m.groups()[2:], IMU_SCALE)]
            db.execute("INSERT INTO imu VALUES (?,?,?,?,?,?,?,?,?,?,?,?)", [s, r[0], int(m[1]), m[2]] + vals)
            continue
        m = MOTOR.match(text)
        if m:
            db.execute(f"INSERT INTO motor VALUES ({','.join('?' * 20)})",
                       [s, r[0]] + [None if g is None else num(g) for g in m.groups()])
            continue
        db.execute("INSERT INTO msg VALUES (?,?,?,?)", (s, r[0], "CORRUPT" if text[:1].isdigit() else text.split(" ")[0], text))
        m = SENS.search(text)
        if m:
            g = m.groups()
            ints = [None if v is None else int(v) for v in g[:14]]
            db.execute(f"INSERT INTO sens VALUES ({','.join('?' * 17)})", [s, r[0]] + ints + [g[14]])
        m = EVT.match(text)
        if m:
            db.execute("INSERT INTO evt VALUES (?,?,?,?,?)", [s, r[0], int(m[1]), m[2], m[3]])
        for prefix, (table, need, spec) in KV.items():
            if text.startswith(prefix):
                row = kv_row(text, need, spec)
                if row is not None and prefix in TIMED:
                    first = text.split()[2] if len(text.split()) > 2 else ""
                    row = [int(first)] + row if first.isdigit() else None
                if row is not None:
                    db.execute(f"INSERT INTO {table} VALUES ({','.join('?' * (len(row) + 2))})", [s, r[0]] + row)
                break
    return db


def show(cur, limit=80):
    names = [d[0] for d in cur.description]
    rows = cur.fetchmany(limit + 1)
    print(" | ".join(names))
    for row in rows[:limit]:
        print(" | ".join("" if v is None else (f"{v:.4g}" if isinstance(v, float) else str(v)) for v in row))
    if len(rows) > limit:
        print(f"... more rows; aggregate or add LIMIT")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sql", nargs="?")
    ap.add_argument("--file", default=LIVE)
    ap.add_argument("--schema", action="store_true")
    ap.add_argument("--trend", type=float)
    a = ap.parse_args()
    db = load(a.file)
    if a.schema:
        for (name, sql) in db.execute("SELECT name, sql FROM sqlite_master"):
            n = db.execute(f"SELECT COUNT(*) FROM {name}").fetchone()[0]
            print(f"{sql}  -- {n} rows")
        return
    if a.trend:
        n = a.trend
        show(db.execute(TREND.format(n=n)))
        return
    show(db.execute(a.sql))


if __name__ == "__main__":
    main()
