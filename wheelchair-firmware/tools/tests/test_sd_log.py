"""SD card ride logs on the laptop: sd_decode.py, chair_sql.py reading a .BIN,
and sd_pull.py's protocol against a pretend chair.

The .BIN files are synthetic: sd_encode.py mirrors the firmware's format, and
when a C++ compiler is there ($CXX, set by tools/run_tests.py, else g++) the
same scenario is also written by the firmware's own code (sd_emit.cpp against
src/sd_log.h) and the two must be identical.

    python -X utf8 -m unittest discover -s tools/tests
"""
import io
import math
import os
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import chair_sql  # noqa: E402
import drive_log  # noqa: E402
import sd_decode  # noqa: E402
import sd_encode as enc  # noqa: E402
import sd_pull  # noqa: E402

CXX = shlex.split(os.environ.get("CXX", "g++"))
VFAULT = ("DBG VFAULT id=2 code=4 name=ABS_OVER_CURRENT ms=7000 imot=-48.70 iin=-3.21 erpm=-8123 duty=-0.456 "
          "vin=52.3 fetC=25.4 n=1 side=L")


def scenario():
    """The same records, in the same order, as tools/tests/sd_emit.cpp writes."""
    records = [enc.text(1000, "DBG EVT 1000 sd-open st=ok file=7 stamp=0badf00d took=180 err=0")]
    for i in range(600):
        ms = 1000 + 20 * i
        lean = i >= 100
        cop_x = (i % 50) / 100 - 0.25 if lean else enc.NAN
        cop_y = (i % 30) / 20 - 0.5 if lean else enc.NAN
        records.append(enc.sample(
            ms, mode=0 if lean else 2,
            flags=((enc.FLAG_RPM_DRIVE | enc.FLAG_SEATED) if lean else enc.FLAG_STOPPED)
            | (enc.FLAG_GUARD_L if i % 97 == 0 else 0),
            ageL=i % 20, ageR=255 if i < 5 else 3,
            speed=((i % 200) - 100) / 100, turn=((i % 50) - 25) / 50,
            targetL=i * 0.25, targetR=i * 0.25 - 10, sentL=i * 0.25 - 1, sentR=i * 0.25 - 11,
            rpmL=i * 0.25 - 2, rpmR=i * 0.25 - 12,
            motorL=(i % 80) * 0.5 - 20, motorR=-((i % 80) * 0.5 - 20),
            batteryL=(i % 40) * 0.25 - 5, batteryR=1.5, vinL=50 + (i % 16) * 0.25, vinR=51.5,
            dutyL=(i % 100) / 100, dutyR=-(i % 100) / 100,
            copX=cop_x, copY=cop_y,
            copDx=cop_x - 0.125 if i >= 150 else enc.NAN, copDy=cop_y + 0.25 if i >= 150 else enc.NAN,
            raw=(372 + i % 500, 400 + i % 300, 4095 - i % 100, 380),
            yawL=(i % 60) / 20 - 1.5 if i >= 120 else enc.NAN, yawR=0.25 if i % 7 else enc.NAN,
            pivot=(i % 5) / 4, brakeLevel=1.0 if i % 33 == 0 else 0.0))
        if i % 50 == 0:
            records.append(enc.text(ms, f"DBG SYS up={ms // 1000} loops=48000 loopMax=850 ctrl=5/6 cpuC=48.2 canRx={i} "
                                        "canTxFail=0 tec=0 rec=0 bt=400000/9000 drop=0/0 btFree=600 cfg=0"))
        if i % 50 == 10:
            records.append(enc.text(ms, f"DBG BATT {ms} lim=8.5 rbL=8.5 rbR=8.5 iinMinL=-3.2 iinMinR=-3.0 "
                                        "vinMaxL=54.1 vinMaxR=54.0 vmin2s=51.9 trips=0"))
        if i == 100:
            records.append(enc.text(ms, f"DBG EVT {ms} mode LEAN sel=LEAN why=selected"))
        if i == 300:
            records.append(enc.text(ms, f"DBG EVT {ms} stop-guard L on meas=9.0 cmd=0.0 n=1"))
            records.append(enc.text(ms, VFAULT))
    return records


class Base(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.data = enc.build(scenario())
        cls.path = os.path.join(cls.tmp, "LEAN0007.BIN")
        with open(cls.path, "wb") as f:
            f.write(cls.data)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)


class DecodeTest(Base):
    def test_header_and_counts(self):
        log = sd_decode.decode(self.data)
        self.assertEqual(log.header, {"version": 1, "stamp": "0badf00d", "file": 7, "boot": 7, "part": 0})
        self.assertEqual(len(log.samples), 600)
        self.assertEqual(len(log.texts), 1 + 12 + 12 + 1 + 2)
        self.assertEqual(log.sectors, len(self.data) // 512 - 1)
        self.assertEqual(log.end, "end of file")
        self.assertEqual(log.dropped, (0, 0))
        self.assertIn("600 samples over 12.0 s (50.0/s)", sd_decode.summary(log))

    def test_every_field_comes_back(self):
        s = sd_decode.decode(self.data).samples
        a = s[310]  # LEAN, offset known, gyro left
        self.assertEqual((a["time_ms"], a["mode"], a["ageL"], a["ageR"]), (7200, "LEAN", 10, 3))
        self.assertEqual((a["rpmDrive"], a["seated"], a["stopped"], a["guardL"], a["safetyBrake"]), (1, 1, 0, 0, 0))
        for key, want in (("speed", 0.10), ("turn", -0.30), ("targetL", 77.5), ("targetR", 67.5), ("sentL", 76.5),
                          ("sentR", 66.5), ("rpmL", 75.5), ("rpmR", 65.5), ("motorL", 15.0), ("motorR", -15.0),
                          ("batteryL", 2.5), ("batteryR", 1.5), ("vinL", 51.5), ("vinR", 51.5), ("dutyL", 0.10),
                          ("dutyR", -0.10), ("copX", -0.15), ("copY", 0.0), ("copDx", -0.275), ("copDy", 0.25),
                          ("yawL", -1.0), ("yawR", 0.25), ("pivot", 0.0), ("brakeLevel", 0.0)):
            self.assertAlmostEqual(a[key], want, places=3, msg=key)
        self.assertEqual((a["rawF"], a["rawB"], a["rawL"], a["rawR"]), (682, 410, 4085, 380))
        # DISARM at the start: no centre of pressure, no gyro, the right VESC not heard from yet.
        b = s[0]
        self.assertEqual((b["mode"], b["stopped"], b["rpmDrive"], b["guardL"], b["ageR"]), ("DISARM", 1, 0, 1, 255))
        self.assertTrue(all(math.isnan(b[k]) for k in ("copX", "copY", "copDx", "copDy", "yawL", "yawR")))
        self.assertAlmostEqual(s[99]["pivot"], 1.0)
        self.assertAlmostEqual(s[33]["brakeLevel"], 1.0)

    def test_text_lines_keep_their_time_and_place(self):
        log = sd_decode.decode(self.data)
        self.assertEqual(log.texts[0], (1000, "DBG EVT 1000 sd-open st=ok file=7 stamp=0badf00d took=180 err=0"))
        self.assertIn((7000, VFAULT), log.texts)
        # In file order: the mode event sits right after the sample of its tick (and that tick's DBG SYS).
        at = next(i for i, item in enumerate(log.items) if item[0] == "text" and "mode LEAN" in item[2])
        self.assertEqual(log.items[at - 1][:2], ("text", 3000))
        self.assertEqual((log.items[at - 2][0], log.items[at - 2][1]["time_ms"]), ("sample", 3000))

    def test_power_cut_mid_sector(self):
        whole = len(self.data) // 512
        log = sd_decode.decode(self.data[:-200])  # the last sector did not reach the card whole
        self.assertEqual(log.sectors, whole - 2)
        self.assertIn("part sector", log.end)
        self.assertGreater(len(log.samples), 550)
        self.assertEqual(log.samples, sd_decode.decode(self.data).samples[:len(log.samples)])

    def test_unclosed_file_stops_at_the_old_data_behind_it(self):
        # A pre-allocated file as it is on the card: this log, then whatever was there before,
        # here the tail of an OLDER log file (valid sectors, CRC and all, but another file's).
        older = enc.build(scenario(), number=3)
        raw = self.data + older[512 * 5:512 * 40] + os.urandom(4096)
        log = sd_decode.decode(raw)
        self.assertEqual(len(log.samples), 600)
        self.assertIn("not this file's data", log.end)
        self.assertEqual(log.sectors_in_file, len(raw) // 512 - 1)

    def test_torn_sector_ends_the_log_there(self):
        raw = bytearray(self.data)
        raw[512 * 10 + 100] ^= 0x40  # sector 10: one bit
        log = sd_decode.decode(bytes(raw))
        self.assertEqual(log.sectors, 9)
        self.assertIn("sector 10: CRC wrong", log.end)

    def test_dropped_records_are_reported(self):
        records = scenario()
        data = enc.build(records[:100] + [enc.drop(1234, 79000)] + records[400:])
        log = sd_decode.decode(data)
        self.assertEqual(log.dropped, (1234, 79000))
        self.assertIn("DROPPED 1234 records", sd_decode.summary(log))
        lines = list(sd_decode.tap_lines(log))
        self.assertTrue(any("SD DROP records=1234 bytes=79000" in line for line in lines))

    def test_a_newer_firmwares_record_is_skipped(self):
        records = scenario()
        unknown = bytes([9, 5]) + b"hello"
        log = sd_decode.decode(enc.build(records[:10] + [unknown] + records[10:]))
        self.assertEqual(len(log.samples), 600)
        self.assertEqual(log.bad_records, 0)

    def test_not_a_log(self):
        for bad in (b"", b"hello", os.urandom(2048), b"LEANSDL1" + bytes(504)):
            with self.assertRaises(sd_decode.NotALog):
                sd_decode.decode(bad)
        newer = bytearray(enc.file_header())
        struct.pack_into("<H", newer, 8, 2)
        struct.pack_into("<I", newer, 508, zlib.crc32(bytes(newer[:508])))
        with self.assertRaisesRegex(sd_decode.NotALog, "format version 2"):
            sd_decode.decode(bytes(newer))

    def test_command_line_writes_both_files(self):
        out = os.path.join(self.tmp, "out")
        stdout, sys.stdout = sys.stdout, io.StringIO()
        try:
            code = sd_decode.main([self.path, "--out-dir", out])
            said = sys.stdout.getvalue()
        finally:
            sys.stdout = stdout
        self.assertEqual(code, 0)
        self.assertIn("DECODE OK: LEAN0007.BIN", said)
        with open(os.path.join(out, "LEAN0007.csv")) as f:
            rows = f.read().splitlines()
        self.assertEqual(rows[0].split(","), sd_decode.COLUMNS)
        self.assertEqual(len(rows), 601)
        self.assertEqual(rows[311].split(",")[:4], ["7200", "LEAN", "0.1000", "-0.3000"])
        self.assertTrue(os.path.exists(os.path.join(out, "LEAN0007.tap.csv")))
        stdout, sys.stdout = sys.stdout, io.StringIO()
        try:
            self.assertEqual(sd_decode.main([os.path.join(self.tmp, "nope.BIN")]), 1)
        finally:
            sys.stdout = stdout


@unittest.skipUnless(shutil.which(CXX[0]), "needs g++ (or $CXX) to build the firmware emitter")
class FirmwareFormatTest(Base):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.exe = os.path.join(cls.tmp, "sd_emit.exe" if os.name == "nt" else "sd_emit")
        subprocess.run([*CXX, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", os.path.join(ROOT, "src"),
                        os.path.join(HERE, "sd_emit.cpp"), "-o", cls.exe], check=True)

    def emit(self, *args):
        path = os.path.join(self.tmp, "emitted.BIN")
        subprocess.run([self.exe, path, *map(str, args)], check=True)
        with open(path, "rb") as f:
            return f.read()

    def test_the_firmware_writes_exactly_what_the_test_encoder_writes(self):
        emitted = self.emit()
        self.assertEqual(len(emitted), len(self.data))
        for sector in range(len(emitted) // 512):
            self.assertEqual(emitted[sector * 512:(sector + 1) * 512], self.data[sector * 512:(sector + 1) * 512],
                             f"sector {sector} differs")

    def test_a_full_buffer_drops_the_oldest_and_says_so(self):
        log = sd_decode.decode(self.emit(8192))
        records, dropped = log.dropped
        self.assertGreater(records, 400)
        self.assertEqual(log.items[0], ("drop", records, dropped))  # the gap comes first: the oldest went
        samples = log.samples
        self.assertEqual(len(samples) + len(log.texts), 628 - records)
        self.assertEqual(samples[-1]["time_ms"], 1000 + 20 * 599)   # the newest are all there
        self.assertEqual([s["time_ms"] for s in samples], list(range(samples[0]["time_ms"], 12981, 20)))


class SqlTest(Base):
    def test_chair_sql_reads_the_bin(self):
        db = chair_sql.load(self.path)
        count = lambda table: db.execute(f"SELECT COUNT(*) FROM {table}").fetchone()[0]  # noqa: E731
        self.assertEqual(count("t"), 600)
        self.assertEqual(count("raw"), 600)
        self.assertEqual(count("cop"), 600)
        self.assertEqual(count("motor"), 600)
        self.assertEqual(count("sys"), 12)
        self.assertEqual(count("batt"), 12)
        self.assertEqual(count("evt"), 3)
        self.assertEqual(count("vfault"), 1)
        row = db.execute("SELECT s, host_time, time_ms, speed, turn, leftTargetRPM, rightSmoothedRPM, stopped, "
                         "leftActualRPM, rightActualRPM, mode, F, total, leftBoostCurrent FROM t WHERE time_ms = 7200"
                         ).fetchone()
        self.assertEqual(row, (7.2, "00:00:07.200", 7200, 0.1, -0.3, 77.5, 66.5, 0, 75.5, 65.5, "LEAN", None, None,
                               None))
        # DISARM: the RPM commands are not live (NULL, as in the Bluetooth row); a VESC not heard from: NULL.
        self.assertEqual(db.execute("SELECT leftTargetRPM, rightActualRPM, leftActualRPM, mode FROM t "
                                    "WHERE time_ms = 1000").fetchone(), (None, None, -2.0, "DISARM"))
        self.assertEqual(db.execute("SELECT curL, curR, dutyL, iinL, iinR, vinL, vinR, pidL, lim FROM motor "
                                    "WHERE time_ms = 7200").fetchone(), (15.0, -15.0, 0.1, 2.5, 1.5, 51.5, 51.5, None,
                                                                         None))
        self.assertEqual(db.execute("SELECT x, y, dx, dy, total FROM cop WHERE time_ms = 7200").fetchone(),
                         (-0.15, 0.0, -0.275, 0.25, None))
        self.assertEqual(db.execute("SELECT x, dx FROM cop WHERE time_ms = 3400").fetchone(), (-0.05, None))
        self.assertEqual(db.execute("SELECT F, B, L, R FROM raw WHERE time_ms = 7200").fetchone(), (682, 410, 4085, 380))
        self.assertEqual(db.execute("SELECT time_ms, kind, detail FROM evt ORDER BY time_ms").fetchall()[1:],
                         [(3000, "mode", "LEAN sel=LEAN why=selected"), (7000, "stop-guard", "L on meas=9.0 cmd=0.0 n=1")])
        self.assertEqual(db.execute("SELECT name, vin, side FROM vfault").fetchone(), ("ABS_OVER_CURRENT", 52.3, "L"))
        self.assertEqual(db.execute("SELECT up, ctrlMax, canRx FROM sys ORDER BY s LIMIT 1 OFFSET 3").fetchone(),
                         (4.0, 6.0, 150.0))
        self.assertEqual(db.execute("SELECT lim, iinMinL, vmin2s FROM batt LIMIT 1").fetchone(), (8.5, -3.2, 51.9))
        kinds = dict(db.execute("SELECT kind, COUNT(*) FROM msg GROUP BY kind").fetchall())
        self.assertEqual(kinds.get("SD"), 2)  # SD FILE and SD END
        self.assertIn("name=LEAN0007.BIN stamp=0badf00d file=7", db.execute(
            "SELECT text FROM msg WHERE kind = 'SD' ORDER BY s").fetchone()[0])

    def test_slip_table_from_gyro_and_wheels(self):
        db = chair_sql.load(self.path)
        # Wheel speeds pass 0.2 m/s (6.3 RPM mean) from sample 54 on.
        # (The first three samples roll backwards at just over 0.2 m/s and have rows too.)
        first = db.execute("SELECT MIN(time_ms) FROM slip WHERE time_ms > 1100").fetchone()[0]
        self.assertEqual(first, 1000 + 20 * 54)
        row = db.execute("SELECT yawWheels, yawGyroL, yawGyroR, ageL, ageR, accL, curL, curR FROM slip "
                         "WHERE time_ms = 7200").fetchone()
        # The right wheel is 10 RPM slower: (-10 RPM x 1.899 m / 60) / 0.60 m = -0.53 rad/s.
        self.assertEqual(row[:5], (-0.53, -1.0, 0.25, 0, 0))
        self.assertAlmostEqual(row[5], 0.25 * sd_decode.CIRC_M / 60 / 0.02, delta=0.02)  # steady 0.25 RPM per sample
        self.assertEqual(row[6:], (15.0, -15.0))
        # No gyro reading: NULL, and the age says so.
        self.assertEqual(db.execute("SELECT yawGyroR, ageR FROM slip WHERE time_ms = ?", (1000 + 20 * 56,)).fetchone(),
                         (None, 9999))

    def test_dbg_sd_line_has_its_table(self):
        line = ("DBG SD 61000 st=ok file=7 kb=1234 buf=640 peak=4096 drop=12/768 wr=2400 maxUs=38 slow=0 cmtUs=5200 "
                "err=0 openMs=180")
        db = chair_sql.load_lines([sd_decode.TAP_HEADER, "19:00:00.000," + line])
        self.assertEqual(db.execute("SELECT time_ms, st, file, kb, buf, peak, dropRecords, dropBytes, wr, maxUs, slow, "
                                    "cmtUs, err, openMs FROM sd").fetchone(),
                         (61000, "ok", 7.0, 1234.0, 640.0, 4096.0, 12.0, 768.0, 2400.0, 38.0, 0.0, 5200.0, 0.0, 180.0))
        # The fields added with the always-on log (2026-12-08); NULL on the older line above.
        line += " age=42 cmt=-1 totKb=1200 stall=0 errs=2 last=stalled mounts=3 del=1 rew=4 hung=0"
        db = chair_sql.load_lines([sd_decode.TAP_HEADER, "19:00:00.000," + line])
        self.assertEqual(db.execute("SELECT age, cmt, totKb, stall, errs, last, mounts, del, rew, hung FROM sd")
                         .fetchone(), (42.0, -1.0, 1200.0, 0.0, 2.0, "stalled", 3.0, 1.0, 4.0, 0.0))

    def test_the_drive_reports_loader_takes_a_bin(self):
        log = drive_log.Log(self.path)
        self.assertEqual(len(log.samples), 600)
        s = next(x for x in log.samples if x.ms == 7200)
        self.assertEqual((s.mode, s.actL, s.actR, s.curL, s.iinL), ("LEAN", 75.5, 65.5, 15.0, 2.5))
        self.assertEqual(len(drive_log.Log(self.path, last=0.05).samples), 151)  # --last 3 s


# ---------------------------------------------------------------- sd_pull against a pretend chair
class PretendChair:
    """What src/sd_store.cpp does on the USB port, as a read()/write() link: the
    three commands, telemetry lines running in between, and optional trouble."""

    CHUNK = 2048

    def __init__(self, files, current=None):
        self.files = dict(files)     # name -> bytes
        self.current = current       # this boot's file: cannot be deleted
        self.out = bytearray()
        self.refuse = None           # "not-disarmed-and-stopped", "no-card", ...
        self.corrupt_at = set()      # offsets whose chunk goes out damaged, once
        self.lose_at = set()         # offsets whose chunk is simply missing, once
        self.abort_at = None         # the chair leaves DISARM at this offset
        self.commands = []
        self.sending = None          # (name, offset)
        self.tick = 0

    def _telemetry(self):
        self.tick += 1
        self.out += (f"DBG R {self.tick} 372 372 372 372\n61000,1,2,3,4,10,370,0.1,0.0,20,20,15,15,0,14,15,0,0,DISARM\n"
                     "DBG SD 1 st=ok file=9\n").encode()

    def write(self, data):
        for line in data.split(b"\n"):
            line = line.strip().decode()
            if not line.startswith("SD "):
                continue
            self.commands.append(line)
            verb = line.split()[1]
            if verb == "STOP":
                self.sending = None
                self.out += b"SD STOP OK\n"
                continue
            if self.refuse:
                self.out += f"SD ERR {verb} why={self.refuse}\n".encode()
            elif verb == "LS":
                for name, data_ in self.files.items():
                    self._telemetry()
                    self.out += f"SD FILE {name} {len(data_)} {int(name == self.current)}\n".encode()
                self.out += f"SD LS OK n={len(self.files)}\n".encode()
            elif verb == "GET":
                name, offset = line.split()[2], int(line.split()[3]) if len(line.split()) > 3 else 0
                if name not in self.files:
                    self.out += b"SD ERR GET why=no-such-file\n"
                else:
                    self.out += f"SD GET OK {name} {len(self.files[name])} {offset}\n".encode()
                    self.sending = (name, offset, 0)
            elif verb == "RM":
                name = line.split()[2]
                if name == self.current:
                    self.out += b"SD ERR RM why=current-file\n"
                elif self.files.pop(name, None) is not None:
                    self.out += f"SD RM OK {name}\n".encode()
                else:
                    self.out += b"SD ERR RM why=fs\n"

    def _step(self):
        name, offset, crc = self.sending
        data = self.files[name]
        self._telemetry()
        if self.abort_at is not None and offset >= self.abort_at:
            self.out += b"SD ERR GET why=aborted\n"
            self.sending = None
            return
        if offset >= len(data):
            self.out += f"SD END {name} {len(data)} {crc:08x}\n".encode()
            self.sending = None
            return
        chunk = data[offset:offset + self.CHUNK]
        self.sending = (name, offset + len(chunk), zlib.crc32(chunk, crc))
        if offset in self.lose_at:
            self.lose_at.discard(offset)
            return
        sent = bytearray(chunk)
        if offset in self.corrupt_at:
            self.corrupt_at.discard(offset)
            sent[7] ^= 0xFF
        self.out += f"SD DATA {offset} {len(chunk)} {zlib.crc32(chunk):08x}\n".encode() + sent + b"\n"

    def read(self, n):
        if not self.out and self.sending:
            self._step()
        take = min(n, len(self.out), 1500)  # in odd-sized pieces, like a serial port
        data, self.out = bytes(self.out[:take]), self.out[take:]
        return data


class PullTest(Base):
    def setUp(self):
        self.dir = tempfile.mkdtemp(dir=self.tmp)
        self.old = enc.build(scenario()[:200], number=5)
        self.chair = PretendChair({"LEAN0005.BIN": self.old, "LEAN0007.BIN": self.data}, current="LEAN0007.BIN")
        self.link = sd_pull.Chair(self.chair, timeout=0.5)
        self._say, sd_pull.say = sd_pull.say, lambda text: None

    def tearDown(self):
        sd_pull.say = self._say

    def read(self, name):
        with open(os.path.join(self.dir, name), "rb") as f:
            return f.read()

    def test_list(self):
        self.assertEqual(self.link.list(), [("LEAN0005.BIN", len(self.old), False),
                                            ("LEAN0007.BIN", len(self.data), True)])

    def test_pull_fetches_checks_and_decodes(self):
        fetched, total, skipped = sd_pull.pull(self.link, self.dir)
        self.assertEqual((fetched, total, skipped), (2, len(self.old) + len(self.data), 0))
        self.assertEqual(self.read("LEAN0007.BIN"), self.data)
        self.assertEqual(self.read("LEAN0005.BIN"), self.old)
        self.assertFalse(os.path.exists(os.path.join(self.dir, "LEAN0007.BIN.part")))
        self.assertEqual(chair_sql.load(os.path.join(self.dir, "LEAN0007.tap.csv")).execute(
            "SELECT COUNT(*) FROM t").fetchone()[0], 600)
        self.assertTrue(os.path.exists(os.path.join(self.dir, "LEAN0005.csv")))
        # Again: the finished file is already here; this boot's file is fetched afresh.
        self.assertEqual(sd_pull.pull(self.link, self.dir), (1, len(self.data), 1))

    def test_a_damaged_and_a_missing_chunk_are_fetched_again(self):
        self.chair.corrupt_at = {4096}
        self.chair.lose_at = {10240}
        sd_pull.pull(self.link, self.dir, only={"LEAN0007.BIN"})
        self.assertEqual(self.read("LEAN0007.BIN"), self.data)
        gets = [c for c in self.chair.commands if c.startswith("SD GET")]
        self.assertEqual(gets, ["SD GET LEAN0007.BIN 0", "SD GET LEAN0007.BIN 4096", "SD GET LEAN0007.BIN 10240"])

    def test_delete_only_after_the_file_is_safe_and_never_this_boots(self):
        sd_pull.pull(self.link, self.dir, delete=True)
        self.assertEqual(list(self.chair.files), ["LEAN0007.BIN"])
        self.assertEqual([c for c in self.chair.commands if c.startswith("SD RM")], ["SD RM LEAN0005.BIN"])
        self.assertEqual(self.read("LEAN0005.BIN"), self.old)

    def test_a_file_that_arrives_wrong_is_not_kept_or_deleted(self):
        # The card's own copy is damaged (one sector): every chunk's CRC is right, the file is not.
        bad = bytearray(self.old)
        bad[512 * 3 + 9] ^= 1
        self.chair.files["LEAN0005.BIN"] = bytes(bad)
        with self.assertRaisesRegex(sd_pull.PullError, "LEAN0005.BIN.part: only 2 of"):
            sd_pull.pull(self.link, self.dir, delete=True)
        self.assertIn("LEAN0005.BIN", self.chair.files)
        self.assertFalse(os.path.exists(os.path.join(self.dir, "LEAN0005.BIN")))

    def test_refusals_and_silence_are_reported(self):
        self.chair.refuse = "not-disarmed-and-stopped"
        with self.assertRaisesRegex(sd_pull.PullError, "DISARM and standing still"):
            sd_pull.pull(self.link, self.dir)
        self.chair.refuse = "no-card"
        with self.assertRaisesRegex(sd_pull.PullError, "no SD card"):
            self.link.list()
        self.chair.refuse = None
        self.chair.abort_at = 6144  # armed while the file was coming
        with self.assertRaisesRegex(sd_pull.PullError, "left DISARM"):
            sd_pull.pull(self.link, self.dir)
        self.assertEqual(os.listdir(self.dir), ["LEAN0005.BIN.part"])  # nothing passed off as a whole file

        class Dead:
            def write(self, data): pass
            def read(self, n): return b""
        with self.assertRaisesRegex(sd_pull.PullError, "stopped answering"):
            sd_pull.Chair(Dead(), timeout=0.2).list()

    def test_garbage_between_replies_is_ignored(self):
        self.chair.out += os.urandom(300).replace(b"\n", b" ") + b"\nSD nonsense\n"
        self.assertEqual(len(self.link.list()), 2)


if __name__ == "__main__":
    unittest.main()
