"""chair_sql.py and chair_summary.py read the firmware's telemetry lines.

The sample lines are in the exact formats the firmware prints (src/vesc_monitor.h,
src/main.cpp; tests/native/vesc_monitor_test.cpp checks the same prefixes).

    python -X utf8 -m unittest discover -s tools/tests
"""
import contextlib
import io
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import chair_sql  # noqa: E402
import chair_summary  # noqa: E402

HEADER = ("host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,leftSmoothedRPM,"
          "rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,leftBoostCurrent,rightBoostCurrent,mode")
LINES = [
    "61000,1,2,3,4,10,370,0.1000,0.0000,20.0000,20.0000,15.0000,15.0000,0,14.0000,15.0000,0.0000,0.0000,LEAN",
    "DBG VESC id=2 age=20 frames=1 erpm=-8000 current=-23.0 duty=0.123 fetC=35.2 vin=52.7 motC=-270.0 iin=-4.5 "
    "ipk=-48.0 iinpk=-6.1 ah=0.1234/0.0000 wh=6.432/0.000 tach=-987654 pid=0.0 ages=20/21/22/23/180 side=L",
    # Older firmware: only the first eight fields.
    "DBG VESC id=26 age=3 frames=5197 erpm=0 current=0.0 duty=0.000 fetC=22.5 vin=0.0",
    # Garbled on the radio: tail lost and the next line run in.
    "DBG VESC id=2 age=0 frames=0 erpm=0 current=0.0 duty=0.000 fetC=0.0 vin= 425 409",
    "DBG VVAL id=2 age=80 fault=0 fetC=25.4 motC=-270.0 imot=-41.23 iin=-3.21 iD=0.12 iQ=-41.23 duty=-0.456 "
    "erpm=-8123 vin=52.3 ah=0.1234/0.0567 wh=6.432/2.500 tach=-123456/654321 pid=0.00 mos=30.1/30.2/30.3 "
    "vD=1.23 vQ=-20.50 st=0 faults=1 last=4 n=12/11/1 lat=9 side=L",
    "DBG VVAL id=26 age=-1 n=0/0/0 side=R",
    "DBG VFAULT id=2 code=4 name=ABS_OVER_CURRENT ms=2000 imot=-48.70 iin=-3.21 erpm=-8123 duty=-0.456 vin=52.3 "
    "fetC=25.4 n=1 side=L",
    "DBG M 61023 -23.0 1.0 -0.123 0.010 -4.5 0.2 -50.1 3.0 -512 10 -500 9 0.0 0.0 1.42",
    "DBG SYS up=61 loops=48000 loopMax=850 ctrl=5/6 cpuC=48.2 canRx=123456 canTxFail=0 tec=0 rec=0 "
    "bt=400000/9000 drop=0/0 btFree=600 cfg=0",
    "DBG SYS up=62 loops=48000 loopMax=900 ctrl=5/7 cpuC=48.3 canRx=124000 canTxFail=0 tec=0 rec=0 "
    "bt=406000/9130 drop=120/1 btFree=12 cfg=0",
    "DBG IO spd=3/2048/S prof=1/150/S btn=0100 pend=0 act=1 sel=LEAN cur=DISARM seated=0",
    "DBG EVT 61000 mode DISARM sel=LEAN why=seat-empty",
    "DBG EVT 61010 btn lean down",
    # Newer firmware: battery voltage per side on the end of DBG M.
    "DBG M 61073 -23.0 1.0 -0.123 0.010 -4.5 0.2 -50.1 3.0 -512 10 -500 9 0.0 0.0 1.42 54.9 52.1",
    # e2a3ab7 (2026-12-01 morning): flawed per-sample glitch counts, not parsed.
    "DBG IO spd=3/2048/S prof=1/150/S btn=0000 pend=0 act=1 sel=LEAN cur=DISARM seated=0 glE=0/0/0 glL=0/0/0/5123",
    "DBG IO spd=3/2048/S prof=1/150/S btn=0000 pend=0 act=1 sel=LEAN cur=LEAN seated=1 gl=0/1/0/7 "
    "glMaxUs=0/4/0/38 pr=2/0/1/1 bn=3/0/0/2 bd=0/0/0/1 bl=0",
    "DBG BTN 61500 src=cal us=12 q=0 k=g mode=LEAN imL=8.2 imR=7.9 iinL=2.1 iinR=2.0 rpmL=60.1 rpmR=59.8 vin=50.3",
    "DBG BTN 61900 src=lean us=145000 q=1 k=p mode=DISARM imL=0.0 imR=0.0 iinL=0.0 iinR=0.0 rpmL=0.0 rpmR=0.0 vin=50.4",
    # Garbled: no ms, then a run-in line.
    "DBG BTN src=cal us=3 q=0 k=g mode=LEAN",
    "DBG BTN 62000 src=cal us=3 q=0 k=g mode=LEAN imL=8.2 DBG BTN 62001 src=cal us=4",
]


class ChairToolsTest(unittest.TestCase):
    def setUp(self):
        fd, self.path = tempfile.mkstemp(suffix=".csv")
        with os.fdopen(fd, "w") as f:
            f.write(HEADER + "\n")
            for i, line in enumerate(LINES):
                f.write(f"12:00:{i:02d}.000,{line}\n")

    def tearDown(self):
        os.remove(self.path)

    def test_sql_tables(self):
        db = chair_sql.load(self.path)
        rows = db.execute("SELECT id, age, frames, motC, iin, ipk, ah, ahc, tach, age1, age5, side FROM vesc ORDER BY s").fetchall()
        self.assertEqual(rows, [(2, 20, 1, -270, -4.5, -48, 0.1234, 0, -987654, 20, 180, "L"),
                                (26, 3, 5197, None, None, None, None, None, None, None, None, None)])
        v = db.execute("SELECT fault, imot, curD, curQ, tach, tachAbs, mos3, voltQ, lastFault, asked, replies, lost, lat "
                       "FROM vval WHERE id = 2").fetchone()
        self.assertEqual(v, (0, -41.23, 0.12, -41.23, -123456, 654321, 30.3, -20.5, 4, 12, 11, 1, 9))
        self.assertEqual(db.execute("SELECT age, asked FROM vval WHERE id = 26").fetchone(), (-1, 0))
        self.assertEqual(db.execute("SELECT id, code, name, time_ms, imot FROM vfault").fetchone(),
                         (2, 4, "ABS_OVER_CURRENT", 2000, -48.7))
        self.assertEqual(db.execute("SELECT time_ms, curL, pidL, accL, rateR, lim, vinL FROM motor ORDER BY s").fetchall(),
                         [(61023, -23, -50.1, -512, 9, 1.42, None), (61073, -23, -50.1, -512, 9, 1.42, 54.9)])
        self.assertEqual(db.execute("SELECT vinR FROM motor WHERE vinR IS NOT NULL").fetchone(), (52.1,))
        self.assertEqual(db.execute("SELECT ctrlMax, dropLines, btFree FROM sys ORDER BY s DESC").fetchone(), (7, 1, 12))
        self.assertEqual(db.execute("SELECT spdPos, spdRaw, spdState, btnLean, btnRemote, act, sel, cur FROM io ORDER BY s").fetchone(),
                         (3, 2048, "S", 0, 1, 1, "LEAN", "DISARM"))
        # Old IO lines parse with the button counts NULL; new ones fill them.
        self.assertEqual(db.execute("SELECT glCal, prLean FROM io ORDER BY s").fetchall(),
                         [(None, None), (None, None), (7, 2)])
        self.assertEqual(db.execute("SELECT glMaxCal, bnLean, bnCal, bdCal, btnLost, cur FROM io WHERE glCal IS NOT NULL")
                         .fetchone(), (38, 3, 2, 1, 0, "LEAN"))
        self.assertEqual(db.execute("SELECT time_ms, src, us, q, k, mode, imL, iinR, rpmL, vin FROM btn ORDER BY s").fetchall(),
                         [(61500, "cal", 12, 0, "g", "LEAN", 8.2, 2.0, 60.1, 50.3),
                          (61900, "lean", 145000, 1, "p", "DISARM", 0, 0, 0, 50.4)])
        self.assertEqual(db.execute("SELECT time_ms, kind, detail FROM evt ORDER BY time_ms").fetchall(),
                         [(61000, "mode", "DISARM sel=LEAN why=seat-empty"), (61010, "btn", "lean down")])
        # The 20 Hz motor line stays out of msg; the rest are kept as text too.
        self.assertEqual(db.execute("SELECT COUNT(*) FROM msg WHERE kind = 'DBG' AND text LIKE 'DBG M %'").fetchone(), (0,))

    def test_blc_table_reads_both_line_lengths(self):
        # DBG BLC <ms> a shift y yc [alat x level]: the last three came with the
        # braking turn fade (2026-12-01); lines from before it give NULL there.
        # Formats as LeanDriveMode::publishBrakeLeanComp prints them
        # (tests/native/brake_lean_comp_test.cpp checks the same strings).
        lines = [HEADER,
                 "12:00:00.000,DBG BLC 6000 -2.01 1.05 1.23 0.18",
                 "12:00:00.050,DBG BLC 6050 -2.01 1.05 1.23 0.18 -0.37 -0.42 1.00",
                 "12:00:00.100,DBG BLC 6100 -1.00 0.00 nan nan 0.25 nan 0.00",
                 # Clipped on the radio part-way through the new fields: not a row.
                 "12:00:00.150,DBG BLC 6150 -1.00 0.00 1.20 1.20 0.25"]
        db = chair_sql.load_lines(lines)
        self.assertEqual(db.execute("SELECT time_ms, a, shift, y, yc, alat, x, level FROM blc ORDER BY s").fetchall(),
                         [(6000, -2.01, 1.05, 1.23, 0.18, None, None, None),
                          (6050, -2.01, 1.05, 1.23, 0.18, -0.37, -0.42, 1.0),
                          (6100, -1.0, 0.0, None, None, 0.25, None, 0.0)])

    def test_imu_tables_empty_on_old_logs(self):
        db = chair_sql.load(self.path)
        self.assertEqual(db.execute("SELECT COUNT(*) FROM imu").fetchone(), (0,))
        self.assertEqual(db.execute("SELECT COUNT(*) FROM imuref").fetchone(), (0,))

    def test_imu_tables(self):
        # Formats from src/main.cpp publishImuRaw / publishImuRefLine / updateFlip.
        lines = [
            "DBG IMU 70000 L 12 -35 998 5 -123 1433 12 -900",
            "DBG IMU 70050 R -998 20 31 0 0 0 -1795 3",
            "DBG IMU 70100 L 12 -35 998 5 -123",                       # clipped on the radio
            "DBG IMU 70150 X 12 -35 998 5 -123 1433 12 -900",          # garbled side
            "DBG IMU 70200 L 12 -35 998 5 -123 1433 12 -900DBG IMU 7",  # run-in
            "DBG IMU 70250 L 1.2 -35 998 5 -123 1433 12 -900",         # not a whole number
            "DBG IMUREF L=0.012/-0.998/0.054 R=0.700/0.000/0.714 "
            "eL=0.4 eR=0.6 aL=1.00 aR=1.01 gL=0.9 gR=1.4 capL=12 capR=-1 nL=100/98/2 nR=100/100/0 latL=4 latR=5 trips=1 "
            "t=2.1/-1.0 tm=3.4/-1.0 rm=12/0 st=on",
            "DBG EVT 71200 would-disarm why=flip tilt=46.0 rate=40 src=both trig=tilt tL=46.0 tR=47.2 rL=40 rR=41 "
            "mode=LEAN",
        ]
        fd, path = tempfile.mkstemp(suffix=".csv")
        with os.fdopen(fd, "w") as f:
            f.write(HEADER + "\n")
            for i, line in enumerate(lines):
                f.write(f"12:00:{i:02d}.000,{line}\n")
        try:
            db = chair_sql.load(path)
            # The line carries mg, 0.1 deg/s and 0.1 deg; the table holds g, deg/s and deg.
            self.assertEqual(db.execute("SELECT time_ms, side, ax, ay, az, gx, gy, gz, roll, pitch FROM imu ORDER BY s")
                             .fetchall(),
                             [(70000, "L", 0.012, -0.035, 0.998, 0.5, -12.3, 143.3, 1.2, -90.0),
                              (70050, "R", -0.998, 0.02, 0.031, 0.0, 0.0, 0.0, -179.5, 0.3)])
            self.assertEqual(db.execute("SELECT refLy, refRz, errR, accR, gyroL, capL, capR, askedL, lostL, "
                                        "repliesR, latR, trips, tL, tR, tmaxL, rmaxL, stL, stR FROM imuref").fetchone(),
                             (-0.998, 0.714, 0.6, 1.01, 0.9, 12, -1, 100, 2, 100, 5, 1, 2.1, -1, 3.4, 12, "o", "n"))
            self.assertEqual(db.execute("SELECT kind, detail FROM evt").fetchone(),
                             ("would-disarm", "why=flip tilt=46.0 rate=40 src=both trig=tilt tL=46.0 tR=47.2 rL=40 "
                                              "rR=41 mode=LEAN"))
            # The raw readings stay out of msg (10 a second); the garbled ones are kept there as text.
            self.assertEqual(db.execute("SELECT COUNT(*) FROM msg WHERE text LIKE 'DBG IMU 70000%'").fetchone(), (0,))
            self.assertEqual(db.execute("SELECT COUNT(*) FROM msg WHERE text LIKE 'DBG IMU 70100%'").fetchone(), (1,))
        finally:
            os.remove(path)

    def test_summary_shows_vesc_health(self):
        chair_summary.PATH = self.path
        out = io.StringIO()
        sys.argv = ["chair_summary.py", "all"]
        with contextlib.redirect_stdout(out):
            chair_summary.main()
        text = out.getvalue()
        self.assertIn("VESC health", text)
        self.assertIn("id 2: status age 20 ms, FET 35.2 C", text)
        self.assertIn("motor current peak -48.0 A, input current peak -6.1 A", text)
        self.assertIn("polls asked/replied/lost 12/11/1, slowest reply 9 ms", text)
        self.assertIn("FAULT 12:00:06.000 id=2 ABS_OVER_CURRENT (code 4): motor -48.70 A", text)
        self.assertIn("WARN: VESC 2 faulted: ABS_OVER_CURRENT", text)
        self.assertIn("left 20 Hz: motor current peak -23.0 A", text)
        self.assertIn("Bluetooth: 6000 B/s sent, dropped 1 lines (120 B)", text)
        self.assertIn("WARN: Bluetooth TX buffer overflowed", text)
        self.assertIn("12:00:11.000 61000 mode DISARM sel=LEAN why=seat-empty", text)
        self.assertIn("WARN: VESC 26: no GET_VALUES reply", text)
        self.assertIn("button pulses: lean 0 glitch / 1 press / 0 bounce; cal 1 glitch, longest 12 us / 0 press", text)
        self.assertIn("WARN: 1 glitch pulse(s) on the cal button line", text)
        # Summarised lines are not repeated in the message list.
        messages = text.split("firmware messages")[-1]
        self.assertNotIn("DBG VVAL", messages)
        self.assertNotIn("DBG M ", messages)


if __name__ == "__main__":
    unittest.main()
