"""chair_lines.py, chair_status.py and chair_watch.py on synthetic tap logs, plus a
replay of two slices of the real 2026-12-01 log (tools/tests/data/).

The synthetic lines use the firmware's formats (src/main.cpp, src/vesc_monitor.h,
src/bench_test.h, src/regen_limit.h, and DBG BTN / the new DBG IO fields from the
button-guard branch), including lines run together and clipped by the Bluetooth link.

    python -X utf8 -m unittest discover -s tools/tests
"""
import argparse
import gzip
import json
import os
import shutil
import sys
import tempfile
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import chair_lines as cl  # noqa: E402
import chair_status  # noqa: E402
import chair_watch  # noqa: E402

HEADER = ("host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,leftSmoothedRPM,"
          "rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,leftBoostCurrent,rightBoostCurrent,mode")
DATA = os.path.join(HERE, "data")


def stamp(t):
    t %= 86400
    return f"{int(t // 3600):02d}:{int(t % 3600 // 60):02d}:{t % 60:06.3f}"


def batt(ms, lim=8.5, rb=(8.5, 8.5), setting=8.5, curve=10.0, vrest=53.31, ok=1, why="base", wait="-",
         fnd=(8.5, 8.5), iin=(0.0, 0.0), vmax=(53.3, 53.4), trips=0, base=8.5):
    """A DBG BATT line as firmware from 2026-12-02 sends it (src/regen_limit.h statusLine)."""
    return (f"DBG BATT {ms} lim={lim:.1f} rbL={rb[0]:.1f} rbR={rb[1]:.1f} iinMinL={iin[0]:.1f} iinMinR={iin[1]:.1f} "
            f"vinMaxL={vmax[0]:.1f} vinMaxR={vmax[1]:.1f} vmin2s=53.3 trips={trips} base={base:.1f} set={setting:.1f} "
            f"curve={curve:.1f} vrest={vrest:.2f} ok={ok} why={why} wait={wait} fndL={fnd[0]:.1f} fndR={fnd[1]:.1f}")


def imu_lines(log, t, ms, sides="LR", acc=((0.012, -0.035, 0.998), (-0.998, 0.020, 0.031)), hz=5):
    """One second of DBG IMU lines as the firmware sends them at 5 HZ (or 10): L and R on alternate
    odd ticks, whole numbers (mg, 0.1 deg/s, 0.1 deg)."""
    for k in range(hz * 2):
        side = "LR"[k % 2]
        if side not in sides:
            continue
        a = acc[k % 2]
        at = t + (0.05 + 0.1 * k if hz == 5 else 0.05 * k)
        log.at(at + 0.004, f"DBG IMU {ms + int((at - t) * 1000)} {side} {a[0] * 1000:.0f} {a[1] * 1000:.0f} "
                           f"{a[2] * 1000:.0f} 5 -12 3 12 -5")


def imuref(i, tilt=(2.0, 1.5), tmax=None, rmax=(3, 2), st="oo", trips=0, lost=(1, 2)):
    tmax = tmax or tilt
    return (f"DBG IMUREF L=0.000/0.000/1.000 R=-1.000/0.000/0.000 eL=0.5 eR=0.7 aL=1.00 aR=1.00 gL=0.5 gR=0.6 "
            f"capL={40 + i} capR={41 + i} nL={100 + 10 * i}/{99 + 10 * i}/{lost[0]} nR={100 + 10 * i}/{98 + 10 * i}/{lost[1]} "
            f"latL=4 latR=5 trips={trips} t={tilt[0]:.1f}/{tilt[1]:.1f} tm={tmax[0]:.1f}/{tmax[1]:.1f} "
            f"rm={rmax[0]:.0f}/{rmax[1]:.0f} st={st}")


OLD_BATT = "DBG BATT 9000 lim=3.0 rbL=3.0 rbR=3.0 iinMinL=0.0 iinMinR=0.0 vinMaxL=53.3 vinMaxR=53.4 vmin2s=53.3 trips=0"


class Log:
    """A synthetic tap log: lines at laptop times (seconds of the day)."""

    def __init__(self, t0=12 * 3600.0):
        self.t0 = t0
        self.lines = []

    def at(self, t, text):
        self.lines.append((self.t0 + t, text))

    def row(self, t, mode="DISARM", rpm=(0.0, 0.0), cmd=(0.0, 0.0)):
        ms = int(t * 1000) + 5000
        self.at(t, f"{ms},0,0,0,0,0,370,0.0000,0.0000,{cmd[0]:.4f},{cmd[1]:.4f},{cmd[0]:.4f},{cmd[1]:.4f},1,"
                   f"{rpm[0]:.4f},{rpm[1]:.4f},0.0000,0.0000,{mode}")

    def motor(self, t, cur=(0.0, 0.0), vin=(53.3, 53.4)):
        ms = int(t * 1000) + 5000
        self.at(t + 0.003, f"DBG M {ms} {cur[0]:.1f} {cur[1]:.1f} 0.000 0.000 0.0 0.0 0.0 0.0 0 0 0 0 0.0 0.0 4.92 "
                           f"{vin[0]:.1f} {vin[1]:.1f}")

    def vesc(self, t, vin=53.3, age=10, fet=28.0, side="LR"):
        for vid, s in ((2, "L"), (26, "R")):
            if s in side:
                self.at(t + 0.05, f"DBG VESC id={vid} age={age} frames=100 erpm=0 current=0.0 duty=0.000 fetC={fet:.1f} "
                                  f"vin={vin:.1f} motC=-74.0 iin=0.0 ipk=0.0 iinpk=0.0 ah=0.0/0.0 wh=0.0/0.0 tach=0 "
                                  f"pid=0.0 ages={age}/{age}/{age}/{age}/{age} side={s}")

    def sys(self, t, up, loops=82000, txfail=0, drop=0):
        self.at(t + 0.06, f"DBG SYS up={up} loops={loops} loopMax=250 ctrl=5/5 cpuC=44.0 canRx=1000 "
                          f"canTxFail={txfail} tec=0 rec=0 bt=100/10 drop=0/{drop} btFree=700 cfg=0")

    def second(self, t, up, mode="DISARM", rpm=(0.0, 0.0), cur=(0.0, 0.0), vin=53.3, io=None,
               stamp="66c78576", **kw):
        """One second of normal traffic: 20 rows + DBG M, and the 1 Hz lines."""
        for i in range(20):
            self.row(t + i * 0.05, mode, rpm)
            self.motor(t + i * 0.05, cur, (vin, vin))
        self.vesc(t, vin, **kw)
        self.sys(t, up)
        self.at(t + 0.07, io or "DBG IO spd=4/2796/S prof=1/716/S btn=0000 pend=0 act=1 sel=DISARM cur=DISARM "
                                "seated=0 gl=0/0/0/0 glMaxUs=0/0/0/0 pr=0/0/0/0 bn=0/0/0/0 bd=0/0/0/0 bl=0")
        self.at(t + 0.08, "DBG SENSORS raw=380/380/411/388 floors=0/0/0/0 W=370 seatLoad=-42 seated=0 calibrated=0 "
                          "calActive=0 railed=0 layout=CORNER")
        if up % 5 == 0 and stamp:
            self.at(t + 0.09, f"DBG BOOT stamp={stamp} new=0 up={up}")

    def write(self, path):
        self.lines.sort(key=lambda x: x[0])
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write(HEADER + "\n")
            for t, text in self.lines:
                f.write(f"{stamp(t)},{text}\n")

    def feed(self, sink):
        self.lines.sort(key=lambda x: x[0])
        for t, text in self.lines:
            sink(t, text)


class TmpDir(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="chair_status_test_")

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def path(self, name="log.csv"):
        return os.path.join(self.dir, name)


# --------------------------------------------------------------------------- line repair

class SplitTest(unittest.TestCase):
    def test_merged_row_and_dbg_line_split_both_whole(self):
        text = ("4963,0,0,0,0,0,370,0.0000,0.0000,nan,nan,nan,nan,1,nan,0.0000,0.0000,0.0000,DISARM"
                "DBG BOOT stamp=0aeb80db new=1 up=5")
        parts = cl.split(text)
        self.assertEqual([p[0][:8] for p in parts], ["4963,0,0", "DBG BOOT"])
        self.assertEqual([p[1] for p in parts], [True, True])

    def test_clipped_head_is_flagged(self):
        parts = cl.split("261628,120,73,0,181,374,465,0.0000,0.0000,nan,nan,nan,nan,1,0.0000,0.0000,0.0000,0.0000,"
                         "DISARDBG EVT 261663 btn-glitch src=cal kind=low")
        self.assertEqual([p[1] for p in parts], [False, True])

    def test_clipped_tails(self):
        self.assertFalse(cl.complete("DBG VESC id=2 age=5 frames=13085 erpm=5257 current=1.8"))
        self.assertTrue(cl.complete("DBG VESC id=2 age=5 frames=1 erpm=0 current=0.0 duty=0.000 fetC=1 vin=53.0 "
                                    "motC=0 iin=0 ipk=0 iinpk=0 ah=0/0 wh=0/0 tach=0 pid=0 ages=1/1/1/1/1 side=L"))
        self.assertFalse(cl.complete("DBG M 51952 1.8 0.7 0.069 0.061 014.9188,15.6922,0.0000,0.0000,DISARM"))
        self.assertTrue(cl.complete("DBG M 465402 0.0 0.0 0.000 0.000 0.0 0.0 0.0 0.0 0 0 0 0 0.0 0.0 0.00 53.3 53.4"))
        self.assertTrue(cl.complete("DBG M 465402 0.0 0.0 0.000 0.000 0.0 0.0 0.0 0.0 0 0 0 0 0.0 0.0 0.00"))
        self.assertFalse(cl.complete(".0 0 0 0 0 0.0 0.0 0.00 53.3 53.5"))
        self.assertTrue(cl.complete("DBG IO spd=4/2795/S prof=1/716/S btn=0000 pend=0 act=1 sel=LEAN cur=LEAN "
                                    "seated=1 gl=0/0/0/74446 glMaxUs=0/0/0/1 pr=4/0/3/5 bn=0/0/0/9 bd=0/0/0/74068 bl=0"))
        self.assertTrue(cl.complete("DBG IO spd=4/2796/S prof=1/716/S btn=0000 pend=0 act=1 sel=DISARM cur=DISARM "
                                    "seated=0 glE=0/0/1 glL=0/0/354/1015"))
        self.assertFalse(cl.complete("DBG IO spd=4/2794/S prof=1/716/S btn=0000 pend=0 act=1 sel=DISARM cur=DISARM "
                                     "seated=0 glE=0/0/0 glL=0/0/"))

    def test_imu_lines_whole_and_clipped(self):
        self.assertTrue(cl.complete("DBG IMU 70000 L 12 -35 998 5 -123 1433 12 -900"))
        self.assertTrue(cl.complete("DBG IMU 4294967295 R -16000 -16000 -16000 -20000 -20000 -20000 -1800 -900"))
        self.assertFalse(cl.complete("DBG IMU 70000 L 12 -35 998 5 -123 1433 12"))
        self.assertFalse(cl.complete("DBG IMU 70000 L 12 -35 998 5 -123 1433 12 -900 4"))
        self.assertFalse(cl.complete("DBG IMU 70000 12 -35 998 5 -123 1433 12 -900"))
        self.assertTrue(cl.complete(imuref(3)))
        self.assertLess(len(imuref(3)), 215)
        self.assertFalse(cl.complete(imuref(3)[:-4]))
        # Run together with a telemetry row by a lost newline: split again, both whole.
        parts = cl.split("4963,0,0,0,0,0,370,0.0000,0.0000,nan,nan,nan,nan,1,nan,0.0000,0.0000,0.0000,LEAN"
                         "DBG IMU 70000 L 12 -35 998 5 -123 1433 12 -900")
        self.assertEqual([p[1] for p in parts], [True, True])

    def test_batt_line_old_and_new_format(self):
        self.assertTrue(cl.complete(OLD_BATT))
        new = batt(9000, lim=3.0, why="trip")
        self.assertTrue(cl.complete(new))
        self.assertLess(len(new), 200)
        self.assertFalse(cl.complete(new[:new.index(" ok=")]))      # the radio clipped the tail
        self.assertFalse(cl.complete(new[:-3]))

    def test_glitch_line_that_lost_its_head_still_counts(self):
        tr = cl.Tracker()
        ev = tr.feed(100.0, "DBG M 101252 0.0 0.0 0.000 0.000 0.0 0.0 0.0 0.0 0 0 0 0 0.0 0.0 0.00 53.VT 101284 "
                            "btn-glitch src=cal kind=low")
        self.assertEqual([(e.kind, e.key) for e in ev], [("glitch", "cal")])
        self.assertEqual(tr.stats["clipped"], 1)


# --------------------------------------------------------------------------- tracker

class TrackerTest(unittest.TestCase):
    def run_log(self, log):
        tr, evs = cl.Tracker(), []
        log.feed(lambda t, text: evs.extend(tr.feed(t, text)))
        return tr, evs

    def kinds(self, evs):
        return [e.kind for e in evs]

    def test_boot_stamp_fault_and_new_build(self):
        log = Log()
        log.second(0, 100)
        log.at(1.0, "DBG BOOT stamp=11111111 new=0 up=101")
        log.at(2.0, "Mode: DISARM")
        log.at(2.01, "Setup successful, ready to drive.")
        log.at(2.2, "DBG VFAULT id=26 code=3 name=DRV ms=3517 imot=0.00 iin=0.00 erpm=0 duty=0.000 vin=4.8 "
                    "fetC=23.8 n=1 side=R")
        log.at(7.0, "DBG BOOT stamp=22222222 new=1 up=5")
        log.at(9.0, "DBG VFAULT id=2 code=4 name=ABS_OVER_CURRENT ms=9000 imot=-48.70 iin=-3.21 erpm=-8123 "
                    "duty=-0.456 vin=52.3 fetC=25.4 n=1 side=L")
        tr, evs = self.run_log(log)
        boot = [e for e in evs if e.kind == "boot"]
        self.assertEqual(len(boot), 1)
        faults = [e for e in evs if e.kind == "fault"]
        self.assertEqual([(f.key, f.data["name"], f.data["boot"], f.data["standby"]) for f in faults],
                         [("R", "DRV", True, True), ("L", "ABS_OVER_CURRENT", False, False)])
        st = [e for e in evs if e.kind == "stamp" and e.data["stamp"] == "22222222"]
        self.assertEqual(st[0].data["was"], "11111111")
        self.assertTrue(st[0].data["new"])

    def test_restart_while_link_down_found_from_uptime(self):
        log = Log()
        for i in range(5):
            log.second(i, 300 + i)
        log.at(5.5, "TAP link down (no data for 5 s); retrying")
        log.at(25.0, "TAP link up on bt:98:DA:60:0A:41:3C")
        # 20 s later the uptime says 7 s: it restarted ~18 s ago, while no line came through
        log.second(25.2, 7)
        log.second(26.2, 8)
        tr, evs = self.run_log(log)
        boots = [e for e in evs if e.kind == "boot"]
        self.assertEqual(len(boots), 1)
        self.assertAlmostEqual(boots[0].t, log.t0 + 25.26 - 7, delta=0.5)
        self.assertIn("link-down", self.kinds(evs))
        self.assertIn("link was down", boots[0].data["why"])

    def test_clipped_uptime_is_not_a_restart(self):
        log = Log()
        for i in range(5):
            log.second(i, 116 + i)
        log.at(5.0, "DBG BOOT stamp=2aed3e97 new=0 up=1DBG R 120010 460 843 978 597")   # real, 20:01:59
        for i in range(5, 8):
            log.second(i + 0.1, 116 + i)
        tr, evs = self.run_log(log)
        self.assertNotIn("boot", self.kinds(evs))

    def test_bench_run_steps_glitches_and_headline(self):
        log = Log()
        log.at(0.0, "DBG BENCH 42102 begin steps=21")
        log.at(0.01, "DBG BENCH 42102 step=creep8 start kind=hold set=8.0 from=0.0 rpmL=0.0 rpmR=0.0")
        log.row(0.5, rpm=(7.0, 7.4))
        log.motor(0.5, cur=(4.0, 3.0))
        log.at(0.6, "DBG EVT 48103 btn-glitch src=cal kind=low")
        log.at(3.0, "DBG BENCH 45102 step=creep8 sum set=8.0 n=401 iL=1.95 isdL=3.59 rpmL=6.99 rsdL=3.24 okL=1 "
                    "iR=1.35 isdR=3.88 rpmR=7.50 rsdR=3.14 okR=1")
        log.at(3.01, "DBG BENCH 45102 step=fwd30 start kind=hold set=30.0 from=0.0 rpmL=7.0 rpmR=7.5")
        log.at(8.0, "DBG BENCH 50102 step=fwd30 sum set=30.0 n=401 iL=1.76 isdL=0.48 rpmL=29.95 rsdL=0.36 okL=1 "
                    "iR=1.25 isdR=0.49 rpmR=29.96 rsdR=0.27 okR=1")
        log.at(8.1, "DBG BENCH 50200 done ms=8100")
        tr, evs = self.run_log(log)
        g = [e for e in evs if e.kind == "glitch"][0]
        self.assertEqual((g.key, g.data["step"]), ("cal", "creep8"))
        self.assertAlmostEqual(g.data["rpm"], 7.4)
        self.assertAlmostEqual(g.data["cur"], 4.0)
        end = [e for e in evs if e.kind == "bench-end"][0]
        self.assertIn("completed in 8.1 s", end.data["outcome"])
        self.assertIsNone(tr.bench)
        h = cl.headline(tr.bench_last)
        self.assertIn("L +", h)                   # 1.76 vs 1.25 A: left draws more
        self.assertIn("check binding", h)

    def test_abort_line_lost_release_says_why(self):
        log = Log()
        log.at(0.0, "DBG BENCH 64047 begin steps=21")
        log.at(0.01, "DBG BENCH 64047 step=fwd30 start kind=hold set=30.0 from=0.0 rpmL=0.0 rpmR=0.0")
        log.at(2.0, "DBG BENCH 82707 released why=button brakeMs=45 still=1")
        tr, evs = self.run_log(log)
        end = [e for e in evs if e.kind == "bench-end"][0]
        self.assertEqual(end.data["abort"], "button")
        self.assertIn("abort line lost", end.data["outcome"])

    def test_mode_changes_with_why_and_lost_lines(self):
        log = Log()
        log.second(0, 50, mode="DISARM")
        log.at(1.10, "Mode: LEAN")
        log.at(1.11, "DBG EVT 6110 mode LEAN sel=LEAN why=selected")
        log.second(1.2, 51, mode="LEAN")
        log.at(2.30, "DBG EVT 7300 brake-latch on why=rail")
        log.at(2.30, "DBG EVT 7300 rail-disarm raw=476/313/605/563")
        log.at(2.31, "Mode: DISARM")
        log.at(2.31, "DBG EVT 7310 mode DISARM sel=DISARM why=selected")
        log.second(2.4, 52, mode="DISARM")
        log.second(4.0, 54, mode="LEAN")     # both mode lines lost: only the rows say LEAN
        tr, evs = self.run_log(log)
        modes = [(e.data["frm"], e.data["to"], e.data["why"]) for e in evs if e.kind == "mode"]
        self.assertEqual(modes[:2], [("DISARM", "LEAN", "selected"), ("LEAN", "DISARM", "selected")])
        self.assertEqual(modes[2][:2], ("DISARM", "LEAN"))
        self.assertIn("lost", modes[2][2])
        self.assertIn("sensor-disarm", self.kinds(evs))
        self.assertIn("brake", self.kinds(evs))

    def test_vesc_write_decoded_and_failure(self):
        log = Log()
        log.at(0.0, "DBG VWRITE 340012 tok=1 L app read id=2 n=1 17:1")
        log.at(0.1, "DBG VWRITE 340027 tok=1 done result=ok why=read")
        log.at(1.0, "DBG VWRITE 347937 tok=9 L app start id=2 n=1 17:0f>1f")
        log.at(1.1, "DBG VWRITE 347950 tok=9 cas-ok")
        log.at(1.6, "DBG VWRITE 348524 tok=9 done result=ok why=written and verified"
                    "DBG VESC id=26 age=19 frames=69615 erpm=0")
        log.at(2.0, "DBG VWRITE 351025 tok=10 R mc start id=26 n=1 339:43960000>43fa0000")
        log.at(2.5, "DBG VWRITE 351605 tok=10 done result=stale why=changed since read")
        log.at(3.0, "DBG VWRITE 352000 R mc refused why=moving")
        tr, evs = self.run_log(log)
        self.assertEqual(self.kinds([e for e in evs if e.kind.startswith("v")]),
                         ["vread", "vwrite", "vwrite", "vwrite-refused"])
        w = [e for e in evs if e.kind == "vwrite"]
        self.assertEqual(w[0].data["changes"], ["can_status_msgs_r1 15→31"])
        self.assertTrue(w[0].data["ok"])
        self.assertEqual(w[1].data["changes"], ["s_pid_min_erpm 300→500"])
        self.assertFalse(w[1].data["ok"])

    def test_regen_lines(self):
        log = Log()
        log.at(0.0, "DBG REGEN set=5.0 id=2 readback=5.0 ok=1 max=30.0")
        log.at(0.1, "DBG REGEN set=5.0 id=26 readback=3.0 ok=0 max=30.0")
        log.at(0.2, "DBG REGEN refused set=7.5 why=not-disarmed")
        log.at(1.0, "DBG EVT 9000 regen-trip vin=57.1 iin=-6.2 limit=5.0 why=over")
        log.at(1.1, "DBG EVT 9100 regen-reset why=readback")
        tr, evs = self.run_log(log)
        self.assertEqual(self.kinds(evs), ["regen-set", "regen-mismatch", "regen-refused", "regen-trip", "regen-reset"])
        self.assertEqual(evs[3].data["why"], "over")

    def test_regen_limit_change_lines(self):
        log = Log()
        log.at(0.0, "DBG EVT 9000 regen-limit lim=3.0 was=8.5 base=8.5 why=trip set=3.0 vrest=53.30")
        log.at(0.1, "DBG EVT 9100 regen-correct id=26 found=3.0 to=8.5")
        log.at(0.2, "DBG REGEN setting=5.0 was=8.5")
        log.at(0.3, "DBG REGEN unknown id=26 why=vesc-silent held=8.5")   # logged, not an event
        tr, evs = self.run_log(log)
        self.assertEqual(self.kinds(evs), ["regen-limit", "regen-correct", "regen-setting"])
        self.assertEqual((evs[0].data["lim"], evs[0].data["was"], evs[0].data["why"]), ("3.0", "8.5", "trip"))
        self.assertEqual((evs[1].data["id"], evs[1].data["found"], evs[1].data["to"]), ("26", "3.0", "8.5"))

    def test_regen_state_from_the_1hz_line_survives_a_lost_event(self):
        log = Log()
        for i in range(5):
            log.at(i, batt(5000 + 1000 * i))                                    # at the baseline: nothing
        for i in range(5, 130):
            log.at(i, batt(5000 + 1000 * i, lim=3.0, rb=(3.0, 3.0), setting=3.0, why="trip"))
        for i in range(130, 135):                                                # the reason changes: said again
            log.at(i, batt(5000 + 1000 * i, lim=3.0, rb=(3.0, 3.0), why="vesc-low", wait="braking"))
        for i in range(135, 140):
            log.at(i, batt(5000 + 1000 * i))
        tr, evs = self.run_log(log)
        st = [e for e in evs if e.kind == "regen-state"]
        self.assertEqual([(e.data["below"], e.data["still"], e.data["why"]) for e in st],
                         [(True, False, "trip"), (True, True, "trip"), (True, True, "trip"),
                          (True, False, "vesc-low"), (False, False, "base")])
        self.assertEqual([round(e.t - 12 * 3600) for e in st], [5, 65, 125, 130, 135])
        self.assertEqual(round(st[-1].data["secs"]), 130)
        self.assertEqual(st[-1].data["was"], 3.0)

    def test_regen_state_needs_the_new_line_and_ignores_clipped_ones(self):
        log = Log()
        for i in range(5):
            log.at(i, OLD_BATT)                                                  # firmware before 2026-12-02
        log.at(6, batt(11000, lim=3.0, why="trip")[:-30])                        # clipped
        tr, evs = self.run_log(log)
        self.assertEqual(evs, [])

    def test_regen_unconfirmed_after_three_lines(self):
        log = Log()
        log.at(0, batt(5000, ok=0, why="no-voltage", wait="no-voltage", rb=(-1.0, -1.0)))   # power-on: not counted
        for i in range(1, 8):
            log.at(i, batt(5000 + 1000 * i, ok=0, rb=(8.5, 3.0), wait="vesc-gave-up"))
        log.at(8, batt(13000))
        tr, evs = self.run_log(log)
        un = [e for e in evs if e.kind == "regen-unconfirmed"]
        self.assertEqual(len(un), 1)
        self.assertEqual((round(un[0].t - 12 * 3600), un[0].data["rbR"], un[0].data["wait"]), (3, 3.0, "vesc-gave-up"))

    def test_boot_starts_the_regen_state_over(self):
        log = Log()
        for i in range(3):
            log.at(i, batt(5000 + 1000 * i, lim=3.0, why="trip"))
        log.at(3.5, "Setup successful, ready to drive.")
        log.at(5, batt(1000, lim=3.0, why="voltage", vrest=55.9, curve=3.0))
        tr, evs = self.run_log(log)
        self.assertEqual([(e.data["why"], e.data["still"]) for e in evs if e.kind == "regen-state"],
                         [("trip", False), ("voltage", False)])

    def test_dbg_btn_glitch_press_and_context(self):
        log = Log()
        log.at(0.0, "DBG BTN 5511 src=cal us=40 q=0 k=g mode=DISARM imL=3.1 imR=2.0 iinL=0.1 iinR=0.1 rpmL=7.5 "
                    "rpmR=-8.0 vin=53.3")
        log.at(0.1, "DBG BTN 5611 src=lean us=25000 q=1 k=p mode=DISARM imL=0.0 imR=0.0 iinL=0.0 iinR=0.0 "
                    "rpmL=0.0 rpmR=0.0 vin=53.3")
        log.at(0.2, "DBG BTN 5711 src=lean us=300 q=0 k=b mode=DISARM imL=0.0 imR=0.0 iinL=0.0 iinR=0.0 "
                    "rpmL=0.0 rpmR=0.0 vin=53.3")
        tr, evs = self.run_log(log)
        self.assertEqual([(e.kind, e.key) for e in evs], [("glitch", "cal"), ("press", "lean"), ("bounce", "lean")])
        self.assertEqual((evs[0].data["us"], evs[0].data["rpm"], evs[0].data["cur"]), (40.0, 8.0, 3.1))

    def test_battery_off_on_and_vesc_silence(self):
        log = Log()
        for i in range(4):
            log.second(i, 100 + i, vin=53.3)
        for i in range(4, 12):                    # battery off: VESC R on 4.8 V standby, L silent
            log.vesc(i, vin=4.8, side="R")
            log.at(i + 0.05, "DBG VESC id=2 age=-1 frames=0 erpm=0 current=0.0 duty=0.000 fetC=0.0 vin=0.0 "
                             "motC=0.0 iin=0.0 ipk=0.0 iinpk=0.0 ah=0.0/0.0 wh=0.0/0.0 tach=0 pid=0.0 "
                             "ages=-1/-1/-1/-1/-1 side=L")
        for i in range(12, 14):
            log.second(i, 100 + i, vin=53.3)
        for i in range(14, 19):                   # battery on, left VESC silent: that's news
            log.vesc(i, vin=53.3, side="R")
            log.at(i + 0.05, "DBG VESC id=2 age=-1 frames=0 erpm=0 current=0.0 duty=0.000 fetC=0.0 vin=0.0 "
                             "motC=0.0 iin=0.0 ipk=0.0 iinpk=0.0 ah=0.0/0.0 wh=0.0/0.0 tach=0 pid=0.0 "
                             "ages=-1/-1/-1/-1/-1 side=L")
        log.second(19, 119)
        tr, evs = self.run_log(log)
        power = [(e.data["on"], e.data["changed"]) for e in evs if e.kind == "power"]
        self.assertEqual(power, [(True, False), (False, True), (True, True)])
        self.assertEqual([e.key for e in evs if e.kind == "vesc-silent"], ["L"])
        self.assertEqual([e.key for e in evs if e.kind == "vesc-back"], ["L"])

    def test_counters_hot_fet_and_bus_over(self):
        log = Log()
        log.sys(0, 100, txfail=1645, drop=0)
        log.sys(1, 101, txfail=1650, drop=3)
        log.vesc(2, vin=57.6, fet=75.0, side="L")
        tr, evs = self.run_log(log)
        k = self.kinds(evs)
        self.assertIn("can-txfail", k)
        self.assertIn("bt-drop", k)
        self.assertIn("hot", k)
        self.assertIn("vbus", k)


# --------------------------------------------------------------------------- reading the file

class ReadSpanTest(TmpDir):
    def test_seek_reads_only_the_window_and_context(self):
        log = Log()
        for i in range(0, 3600, 1):
            log.at(i, f"DBG SYS up={i} loops=1 loopMax=1 ctrl=5/5 cpuC=40 canRx=1 canTxFail=0 tec=0 rec=0 "
                      f"bt=1/1 drop=0/0 btFree=1 cfg=0")
        log.write(self.path())
        sp = cl.read_span(self.path(), last=30, context=60)
        self.assertEqual(sp["end"], log.t0 + 3599)
        self.assertEqual(sp["start"], log.t0 + 3569)
        times = [t for t, _, _ in sp["lines"]]
        self.assertGreaterEqual(min(times), log.t0 + 3509)
        self.assertEqual(len(times), 91)

    def test_log_across_midnight(self):
        log = Log(t0=23 * 3600 + 59 * 60)   # 23:59:00
        for i in range(120):
            log.at(i, f"DBG BOOT stamp=11111111 new=0 up={i}")
        log.write(self.path())
        with open(self.path(), "rb") as f:
            f.readline()
            norm = cl.Clock(cl.first_time(f))
        sp = cl.read_span(self.path(), start=norm.parse("00:00:30"), end=norm.parse("00:00:40"))
        texts = [x for _, _, x in sp["lines"]]
        self.assertEqual(texts[0], "DBG BOOT stamp=11111111 new=0 up=90")
        self.assertEqual(len(texts), 11)


# --------------------------------------------------------------------------- status

class StatusTest(TmpDir):
    def make(self):
        log = Log()
        for i in range(40):
            log.second(i, 200 + i, mode="DISARM")
        log.at(10.5, "DBG VCONF id=2 cmd=17 len=279 off=0 117d217eb802000000fa40a00000003200051f1002000107")
        log.at(10.6, "DBG VCONF id=26 cmd=17 len=279 off=0 117d217eb802000000fa40a00000003200050f1002000107")
        log.at(20.0, "DBG BENCH 25000 begin steps=21")
        log.at(20.01, "DBG BENCH 25000 step=creep8 start kind=hold set=8.0 from=0.0 rpmL=0.0 rpmR=0.0")
        for k in range(6):
            log.at(21 + k * 0.3, f"DBG EVT {26000 + k} btn-glitch src=cal kind=low")
        log.at(30.0, "DBG VFAULT id=2 code=4 name=ABS_OVER_CURRENT ms=35000 imot=-48.7 iin=-3.2 erpm=-8123 "
                     "duty=-0.456 vin=52.3 fetC=25.4 n=1 side=L")
        log.at(31.0, "TAP link down (no data for 5 s); retrying")
        log.at(33.0, "TAP link up on bt:98:DA:60:0A:41:3C")
        log.write(self.path())
        return log

    def status(self, *args):
        opts = dict(file=self.path(), last=30, since=None, until=None, context=300, json=True, timing=False)
        opts.update(dict(args))
        return chair_status.build(argparse.Namespace(**opts))

    def test_alerts_and_sections(self):
        self.make()
        S = self.status(("last", 25))
        kinds = [a["kind"] for a in S["alerts"]]
        self.assertEqual(kinds[0], "fault")                  # worst first
        for k in ("glitch", "link-down"):
            self.assertIn(k, kinds)
        g = [a for a in S["alerts"] if a["kind"] == "glitch"][0]
        self.assertEqual((g["line"], g["n"], g["bench_steps"]), ("cal", 6, {"creep8": 6}))
        self.assertEqual(S["activity"]["bench"]["state"], "running")
        self.assertEqual(S["activity"]["bench"]["step"], "creep8")
        self.assertEqual(S["firmware"]["stamp"], "66c78576")
        self.assertEqual(S["mode"]["battery"], "on")
        self.assertAlmostEqual(S["link"]["rows_per_s"], 20, delta=2)
        self.assertEqual(S["vesc_cfg"]["values"]["L"]["can_status_msgs_r1"], 31)
        self.assertEqual(S["vesc_cfg"]["values"]["R"]["can_status_msgs_r1"], 15)
        self.assertIn("msgs1", S["vesc_cfg"]["differ"])
        json.dumps(S)                                        # --json must serialise

    def test_text_is_one_screen_with_alerts_first(self):
        self.make()
        S = self.status(("last", 25))
        text = chair_status.render(S)
        lines = text.splitlines()
        self.assertLessEqual(len(lines), 40)
        self.assertTrue(lines[1].startswith("ALERTS"))
        for prefix in ("Link", "Firmware", "Mode", "VESC L", "VESC R", "VESC cfg", "Regen", "Buttons", "Sensors",
                       "Drive", "Activity"):
            self.assertTrue(any(l.startswith(prefix) for l in lines), prefix)
        self.assertIn("msgs1 31≠15", text)

    def test_since_until_window(self):
        self.make()
        S = self.status(("since", "12:00:05"), ("until", "12:00:15"))
        self.assertEqual((S["window"]["start"], S["window"]["end"]), ("12:00:05", "12:00:15"))
        self.assertFalse([a for a in S["alerts"] if a["kind"] in ("fault", "glitch")])

    def test_old_firmware_without_new_lines(self):
        log = Log()
        for i in range(10):
            log.second(i, 50 + i, io="DBG IO spd=4/2796/S prof=1/716/S btn=0000 pend=0 act=1 sel=DISARM "
                                     "cur=DISARM seated=0")
        log.write(self.path())
        S = self.status(("last", 8))
        self.assertIsNone(S["regen"]["limit"])
        self.assertIsNone(S["buttons"]["io_kind"])
        chair_status.render(S)

    def regen_log(self, lines):
        """40 s of normal traffic plus one DBG BATT line a second from lines(i)."""
        log = Log()
        for i in range(40):
            log.second(i, 200 + i, mode="DISARM")
            log.at(i + 0.8, lines(i))
        return log

    def test_regen_at_the_baseline_is_quiet(self):
        self.regen_log(lambda i: batt(5000 + 1000 * i)).write(self.path())
        S = self.status(("last", 20))
        self.assertFalse([a for a in S["alerts"] if a["kind"].startswith("regen")])
        r = S["regen"]
        self.assertEqual((r["limit"], r["base"], r["setting"], r["why"], r["confirmed"], r["below_now"]),
                         (8.5, 8.5, 8.5, "base", True, False))
        line = [l for l in chair_status.render(S).splitlines() if l.startswith("Regen")][0]
        self.assertIn("limit 8.5 A = baseline (why=base)", line)
        self.assertIn("pack 53.31 V at rest allows 10.0 A", line)
        self.assertIn("VESCs confirmed (read-back L/R 8.5/8.5, first read 8.5/8.5)", line)

    def test_regen_below_baseline_after_a_trip_is_the_top_alert(self):
        log = self.regen_log(lambda i: batt(5000 + 1000 * i) if i < 25 else
                             batt(5000 + 1000 * i, lim=3.0, rb=(3.0, 3.0), setting=3.0, why="trip", trips=1))
        log.at(24.9, "DBG EVT 29900 regen-trip vin=56.9 iin=-14.8 limit=8.5 why=fault vmin2s=53.3 faultL=1 faultR=0")
        log.at(24.91, "DBG EVT 29900 regen-limit lim=3.0 was=8.5 base=8.5 why=trip set=3.0 vrest=53.30")
        log.write(self.path())
        S = self.status(("last", 20))
        kinds = [a["kind"] for a in S["alerts"]]
        for k in ("regen-below", "regen-trip", "regen-limit"):
            self.assertIn(k, kinds)
        a = [a for a in S["alerts"] if a["kind"] == "regen-below"][0]
        self.assertEqual((a["severity"], a["lim"], a["base"], a["why"], a["since"]), (0, 3.0, 8.5, "trip", "12:00:25"))
        self.assertIn("REGEN LIMIT 3.0 A is BELOW the 8.5 A baseline since 12:00:25 (why=trip", a["text"])
        self.assertIn('chair_config.py set "regen" 5.5, then 8, then 8.5', a["text"])
        text = chair_status.render(S)
        self.assertIn("limit 3.0 A BELOW the 8.5 A baseline (why=trip)", text)
        self.assertLess(text.index("REGEN LIMIT"), text.index("Link "))            # in ALERTS, before the sections
        # A window that starts after the trip still says so: it comes from every 1 Hz line.
        S = self.status(("last", 5))
        a = [a for a in S["alerts"] if a["kind"] == "regen-below"][0]
        self.assertEqual((a["severity"], a["since"]), (0, "before 12:00:34"))
        self.assertNotIn("regen-trip", [x["kind"] for x in S["alerts"]])

    def test_regen_on_a_full_pack_and_a_baseline_that_is_not_stored(self):
        self.regen_log(lambda i: batt(5000 + 1000 * i, lim=4.0, rb=(4.0, 4.0), curve=4.0, vrest=54.2, why="voltage",
                                      fnd=(3.0, 8.5))).write(self.path())
        S = self.status(("last", 20))
        a = {x["kind"]: x for x in S["alerts"]}
        self.assertEqual(a["regen-below"]["severity"], 1)                        # expected on a full pack, still said
        self.assertIn("why=voltage, pack 54.20 V at rest: pack near full", a["regen-below"]["text"])
        self.assertEqual(a["regen-not-stored"]["sides"], ["L"])
        self.assertIn("VESC L held 3.0 A when first read, not the 8.5 A baseline", a["regen-not-stored"]["text"])
        self.assertIn("tools\\vesc_set.py set l_in_current_min=-8.5 --yes", a["regen-not-stored"]["text"])

    def test_regen_was_below_above_and_unconfirmed(self):
        self.regen_log(lambda i: batt(5000 + 1000 * i, lim=3.0, why="vesc-low", wait="braking") if 22 <= i < 26 else
                       batt(5000 + 1000 * i)).write(self.path())
        a = {x["kind"]: x for x in self.status(("last", 20))["alerts"]}
        self.assertNotIn("regen-below", a)
        self.assertEqual((a["regen-was-below"]["secs"], a["regen-was-below"]["severity"]), (4, 2))
        self.regen_log(lambda i: batt(5000 + 1000 * i, lim=10.0, rb=(10.0, 10.0), setting=10.0, why="setting")
                       ).write(self.path())
        a = {x["kind"]: x for x in self.status(("last", 20))["alerts"]}
        self.assertIn("regen limit 10.0 A is above the 8.5 A baseline", a["regen-above"]["text"])
        self.regen_log(lambda i: batt(5000 + 1000 * i, ok=0 if i >= 30 else 1, rb=(8.5, 3.0), wait="vesc-gave-up")
                       ).write(self.path())
        S = self.status(("last", 20))
        a = {x["kind"]: x for x in S["alerts"]}
        self.assertEqual(a["regen-unconfirmed"]["secs"], 10)
        self.assertIn("want 8.5 A, read-back L/R 8.5/3.0; waiting for: vesc-gave-up", a["regen-unconfirmed"]["text"])
        self.assertIn("VESCs NOT CONFIRMED", chair_status.render(S))

    def test_regen_line_from_firmware_before_the_baseline(self):
        self.regen_log(lambda i: OLD_BATT).write(self.path())
        S = self.status(("last", 20))
        self.assertEqual((S["regen"]["limit"], S["regen"]["base"]), (3.0, None))
        self.assertFalse([a for a in S["alerts"] if a["kind"].startswith("regen")])
        self.assertIn("Regen     limit 3.0 A (read-back L/R 3.0/3.0)", chair_status.render(S))

    def test_imu_line_latest_values_rate_and_age(self):
        log = Log()
        for i in range(10):
            log.second(i, 50 + i, mode="LEAN")
            imu_lines(log, i, 5000 + 1000 * i)
            log.at(i + 0.9, imuref(i, tilt=(2.0, 1.5), tmax=(3.4, 2.9) if i == 6 else None, rmax=(12, 10)))
        log.write(self.path())
        S = self.status(("last", 8))
        im = S["imu"]
        self.assertEqual(im["L"]["acc"], [0.012, -0.035, 0.998])
        self.assertEqual(im["R"]["acc"], [-0.998, 0.02, 0.031])
        self.assertEqual((im["L"]["gyro"], im["L"]["roll"], im["L"]["pitch"]), ([0.5, -1.2, 0.3], 1.2, -0.5))
        self.assertAlmostEqual(im["L"]["hz"], 5.0, delta=0.4)
        self.assertAlmostEqual(im["R"]["hz"], 5.0, delta=0.4)
        self.assertLess(im["R"]["age_s"], 0.2)
        self.assertEqual((im["tilt"], im["max_tilt"], im["max_rate"], im["state"]), ([2.0, 1.5], [3.4, 2.9], [12, 10], ["o", "o"]))
        self.assertEqual(im["would_flip"], 0)
        self.assertFalse([a for a in S["alerts"] if a["kind"].startswith(("imu", "flip", "would"))])
        text = chair_status.render(S)
        line = [l for l in text.splitlines() if l.startswith("IMU ")]
        self.assertEqual(len(line), 1)                       # one line
        self.assertIn("L acc +0.012/-0.035/+0.998 g, gyro +0.5/-1.2/+0.3 °/s, roll/pitch +1.2/-0.5° (", line[0])
        self.assertIn("R acc -0.998/+0.020/+0.031 g", line[0])
        self.assertRegex(line[0], r"\(5\.\d Hz, 0\.\d s ago\)")
        self.assertIn("tilt L/R 2.0/1.5° (max 3.4/2.9°, rate max 12/10 °/s) · IMUs ok/ok", line[0])
        self.assertIn("each VESC's own axes", line[0])
        json.dumps(S)

    def test_flip_seen_by_the_log_only_detector_is_a_would_disarm_alert(self):
        log = Log()
        for i in range(10):
            log.second(i, 50 + i, mode="LEAN")
            imu_lines(log, i, 5000 + 1000 * i)
            log.at(i + 0.9, imuref(i, tilt=(46.0, 47.2) if i >= 5 else (2.0, 1.5), trips=max(0, i - 4)))
        for i in range(5, 8):   # at most one a second while it lasts
            log.at(i + 0.2, f"DBG EVT {5200 + 1000 * i} would-disarm why=flip tilt=46.0 rate=40 src=both trig=tilt "
                            f"tL=46.0 tR=47.2 rL=40 rR=41 mode=LEAN")
        log.write(self.path())
        S = self.status(("last", 9))
        a = [x for x in S["alerts"] if x["kind"] == "would-disarm"]
        self.assertEqual([(x["what"], x["n"], x["severity"]) for x in a], [("flip", 3, 1)])
        self.assertIn("would-disarm flip, log-only build: NO disarm ×3 12:00:05–12:00:07 tilt=46.0 rate=40 src=both "
                      "trig=tilt tL=46.0 tR=47.2 rL=40 rR=41 mode=LEAN", a[0]["text"])
        # It stayed in LEAN: no mode change, no brake, no "flip" stop alert.
        self.assertEqual(S["mode"]["mode"], "LEAN")
        self.assertFalse([x for x in S["alerts"] if x["kind"] in ("flip", "brake")])
        self.assertEqual(S["imu"]["would_flip"], 3)
        self.assertIn("flip detected (log only, no stop) ×3", chair_status.render(S))

    def test_imu_switched_off_or_silent_is_said_once_not_per_line(self):
        log = Log()
        for i in range(10):
            log.second(i, 50 + i)
            imu_lines(log, i, 5000 + 1000 * i, sides="L")      # the right VESC sends no readings
            log.at(i + 0.9, imuref(i, tilt=(2.0, -1.0), st="oz"))
        log.at(1.5, "DBG EVT 6500 imu-state R s>z")
        log.write(self.path())
        S = self.status(("last", 5))                           # the imu-state line is outside this window
        a = {x["kind"]: x for x in S["alerts"]}
        self.assertEqual(a["imu-off"]["side"], "R")
        self.assertIn("VESC R IMU reads all zeros", a["imu-off"]["text"])
        self.assertIsNone(S["imu"]["R"])
        line = [l for l in chair_status.render(S).splitlines() if l.startswith("IMU ")][0]
        self.assertIn("R no DBG IMU lines", line)
        self.assertIn("IMUs ok/OFF", line)
        S = self.status(("last", 9))                           # ... and inside this one
        self.assertIn("imu-state", [x["kind"] for x in S["alerts"]])
        self.assertIn("it reads all zeros", [x for x in S["alerts"] if x["kind"] == "imu-state"][0]["text"])

    def test_no_imu_lines_says_so(self):
        log = Log()
        for i in range(5):
            log.second(i, 50 + i)
        log.write(self.path())
        S = self.status(("last", 4))
        self.assertIsNone(S["imu"])
        self.assertIn('IMU       no DBG IMU in window (firmware before 2026-12-02, or the "VESC IMU log" setting is OFF)',
                      chair_status.render(S))

    def test_cop_jump_live_is_noted_not_an_alert(self):
        log = Log()
        for i in range(10):
            log.second(i, 50 + i, mode="LEAN")
        log.at(3.5, "DBG EVT 8500 cop-jump-live raw=799/872/604/743")
        log.at(6.5, "DBG EVT 11500 cop-jump-live raw=684/895/474/648")
        log.write(self.path())
        S = self.status(("last", 9))
        self.assertFalse([a for a in S["alerts"] if a["kind"] in ("sensor-disarm", "brake")])
        self.assertEqual(S["sensors"]["cop_jump_live"]["n"], 2)
        self.assertEqual(S["sensors"]["cop_jump_live"]["raw"], "684/895/474/648")
        self.assertIn("CoP jumps, all channels live (no disarm) ×2", chair_status.render(S))

    def test_vesc_cfg_with_one_side_silent(self):
        log = Log()
        for i in range(10):
            log.second(i, 50 + i)
        log.at(5.5, "DBG VCONF id=26 cmd=17 len=279 off=0 117d217eb802000000fa40a00000003200050f1002000107")
        log.write(self.path())
        text = chair_status.render(self.status(("last", 9)))
        cfg = [l for l in text.splitlines() if l.startswith("VESC cfg")][0]
        self.assertIn("VESC cfg  R dump", cfg)
        self.assertIn("msgs1 15", cfg)
        self.assertIn("[L: no dump in window]", cfg)
        self.assertNotIn("≠", cfg)

    def test_would_disarm_is_an_alert(self):
        log = Log()
        for i in range(10):
            log.second(i, 50 + i, mode="LEAN")
        for k in range(3):
            log.at(3.5 + k, f"DBG EVT {8500 + k * 1000} would-disarm why=rail raw=340/784/4095/465")
        log.at(7.5, "DBG EVT 12500 would-disarm why=seat-empty mode=LEAN")
        log.write(self.path())
        S = self.status(("last", 9))
        a = [a for a in S["alerts"] if a["kind"] == "would-disarm"]
        self.assertEqual([(x["what"], x["n"]) for x in a], [("rail", 3), ("seat-empty", 1)])
        self.assertIn("would-disarm seat-empty, log-only build: NO disarm ×1 12:00:07 mode=LEAN",
                      chair_status.render(S))
        self.assertIn("would-disarm rail, log-only build: NO disarm ×3", chair_status.render(S))


# --------------------------------------------------------------------------- watcher

class WatchTest(unittest.TestCase):
    def run_watch(self, log, quiet_bench=False):
        out = []
        w = chair_watch.Watch(out=out.append, quiet_bench=quiet_bench)
        log.feed(w.feed)
        w.flush()
        return out

    def check_lines(self, out):
        for line in out:
            self.assertRegex(line, r"^\d\d:\d\d:\d\d")
            self.assertLess(len(line), 160)
            self.assertNotIn("DBG ", line)

    def test_glitches_aggregated_per_ten_seconds(self):
        log = Log()
        for i in range(30):
            log.second(i, 100 + i)
        for k in range(50):                          # 2 per second for 25 s on CAL
            log.at(2 + k * 0.5, f"DBG EVT {k} btn-glitch src=cal kind=low")
        out = self.run_watch(log)
        self.check_lines(out)
        g = [l for l in out if "CAL glitches" in l]
        # 10 s, then (still glitching) one line for up to a minute, cut short when it stops
        self.assertEqual(len(g), 2, g)
        self.assertIn("12:00:02–12:00:11 CAL glitches ×20", g[0])
        self.assertIn("12:00:12–12:00:26 CAL glitches ×30 (still going", g[1])

    def test_quiet_bench_holds_glitch_lines_to_the_end(self):
        log = Log()
        for i in range(40):
            log.second(i, 100 + i, rpm=(7.0, 7.0))
        log.at(1.0, "DBG BENCH 1000 begin steps=21")
        log.at(1.01, "DBG BENCH 1000 step=creep8 start kind=hold set=8.0 from=0.0 rpmL=0.0 rpmR=0.0")
        for k in range(23):
            log.at(2 + k * 1.2, f"DBG EVT {k} btn-glitch src=cal kind=low")
        log.at(35.0, "DBG BENCH 35000 done ms=34000")
        out = self.run_watch(log, quiet_bench=True)
        self.check_lines(out)
        self.assertIn("bench run started", out[0])
        self.assertIn("bench ended", out[1])
        self.assertIn("CAL glitches ×23 (bench creep8, 7 RPM", out[2])
        self.assertEqual(len([l for l in out if "glitches" in l]), 1)
        out = self.run_watch(log, quiet_bench=False)
        self.assertGreater(len([l for l in out if "glitches" in l]), 1)

    def test_link_flapping_collapses(self):
        log = Log()
        log.second(0, 10)
        log.at(1.0, "TAP link down (no data for 5 s); retrying")
        log.at(3.0, "TAP link up on bt:x")
        for i, t in enumerate((4.0, 6.0, 8.0)):
            log.at(t, "TAP link down (no data for 5 s); retrying")
            log.at(t + 1, "TAP link up on bt:x")
        for i in range(10, 60):
            log.second(i, 10 + i)
        out = self.run_watch(log)
        self.check_lines(out)
        link = [l for l in out if "link" in l]
        self.assertEqual(len(link), 2, link)
        self.assertIn("link DOWN (no data for 5 s)", link[0])
        self.assertIn("link flapping: 3 more drop(s); up since 12:00:09", link[1])

    def test_mode_burst_is_one_line_and_fault_is_immediate(self):
        log = Log()
        log.second(0, 10, mode="LEAN")
        log.at(1.10, "DBG EVT 6110 brake-latch on why=seat-empty")
        log.at(1.10, "Mode: DISARM")
        log.at(1.11, "DBG EVT 6110 mode DISARM sel=LEAN why=seat-empty")
        log.at(1.12, "Mode: LEAN")
        log.at(1.12, "DBG EVT 6112 mode LEAN sel=LEAN why=selected")
        log.at(1.13, "DBG EVT 6113 rail-disarm raw=476/313/605/563")
        log.at(1.13, "Mode: DISARM")
        log.at(1.13, "DBG EVT 6113 mode DISARM sel=DISARM why=selected")
        log.second(1.2, 11, mode="DISARM")
        log.at(2.5, "DBG VFAULT id=2 code=4 name=ABS_OVER_CURRENT ms=9000 imot=-48.70 iin=-3.21 erpm=-8123 "
                    "duty=-0.456 vin=52.3 fetC=25.4 n=1 side=L")
        log.second(2.6, 12, mode="DISARM")
        out = self.run_watch(log)
        self.check_lines(out)
        self.assertEqual(len(out), 2, out)
        self.assertIn("mode LEAN→DISARM (seat-empty)→LEAN (selected)→DISARM (selected)", out[0])
        self.assertIn("safety brake ON (seat-empty)", out[0])
        self.assertIn("SENSOR FAULT rail-disarm", out[0])
        self.assertIn("VESC L FAULT ABS_OVER_CURRENT", out[1])

    def test_regen_limit_change_printed_once_then_reminded_each_minute(self):
        log = Log()
        for i in range(200):
            log.second(i, 200 + i, mode="LEAN")
            below = 20 <= i < 150
            log.at(i + 0.8, batt(5000 + 1000 * i, lim=3.0, rb=(3.0, 3.0), setting=3.0, why="trip") if below else
                   batt(5000 + 1000 * i))
        log.at(19.9, "DBG EVT 24900 regen-trip vin=56.9 iin=-14.8 limit=8.5 why=fault vmin2s=53.3 faultL=1 faultR=0")
        log.at(19.91, "DBG EVT 24910 regen-limit lim=3.0 was=8.5 base=8.5 why=trip set=3.0 vrest=53.30")
        log.at(149.5, "DBG EVT 154500 regen-limit lim=8.5 was=3.0 base=8.5 why=base set=8.5 vrest=53.30")
        out = self.run_watch(log)
        self.check_lines(out)
        regen = [l for l in out if "regen" in l.lower()]
        self.assertEqual(len(regen), 5, regen)
        self.assertIn("12:00:19 REGEN-TRIP why=fault vin=56.9 iin=-14.8 limit=8.5", regen[0])
        self.assertEqual(regen[1], "12:00:19 REGEN LIMIT 3.0 A BELOW the 8.5 A baseline (was 8.5) why=trip")
        self.assertEqual(regen[2], "12:01:20 REGEN LIMIT still 3.0 A, below the 8.5 A baseline for 1 min (why=trip)")
        self.assertEqual(regen[3], "12:02:20 REGEN LIMIT still 3.0 A, below the 8.5 A baseline for 2 min (why=trip)")
        self.assertEqual(regen[4], "12:02:29 regen limit 8.5 A (was 3.0) why=base")

    def test_regen_below_baseline_is_said_even_when_the_event_line_was_lost(self):
        log = Log()
        for i in range(40):
            log.second(i, 200 + i, mode="LEAN")
            log.at(i + 0.8, batt(5000 + 1000 * i, lim=4.0, rb=(4.0, 4.0), curve=4.0, vrest=54.2, why="voltage")
                   if 10 <= i < 30 else batt(5000 + 1000 * i))
        log.at(31.2, "DBG EVT 36200 regen-correct id=26 found=3.0 to=8.5")
        out = self.run_watch(log)
        self.check_lines(out)
        regen = [l for l in out if "regen" in l.lower()]
        self.assertEqual(regen, [
            "12:00:10 REGEN LIMIT 4.0 A is BELOW the 8.5 A baseline (why=voltage: pack near full; comes back by itself "
            "as it is used)",
            "12:00:30 regen limit back at 8.5 A (baseline 8.5) after 20 s below",
            "12:00:31 VESC id=26 was found holding 3.0 A of regen; set to 8.5 A"])

    def test_flip_stop_in_the_mode_burst(self):
        log = Log()
        log.second(0, 10, mode="LEAN")
        log.at(1.10, "DBG EVT 6110 flip tilt=52.0 rate=130 src=both trig=rate tL=52.0 tR=53.0 rL=130 rR=135 mode=LEAN")
        log.at(1.10, "DBG EVT 6110 brake-latch on why=flip")
        log.at(1.10, "Mode: DISARM")
        log.at(1.11, "DBG EVT 6110 mode DISARM sel=DISARM why=flip")
        log.second(1.2, 11, mode="DISARM")
        log.at(2.5, "DBG EVT 7500 flip-blocked btn=remote why=not-lean tL=80.0 tR=81.0")
        log.at(3.5, "DBG EVT 8500 imu-level L why=request before=12.0 err=0.4 up=0.000/0.000/1.000")
        log.second(3.6, 12, mode="DISARM")
        out = self.run_watch(log)
        self.check_lines(out)
        self.assertEqual(len(out), 3, out)
        self.assertIn("FLIP STOP tilt 52° rate 130°/s src both trig rate", out[0])
        self.assertIn("mode LEAN→DISARM (flip)", out[0])
        self.assertIn("safety brake ON (flip)", out[0])
        self.assertIn("remote press ignored (not-lean", out[1])
        self.assertIn("IMU L levelled (request; was 12.0°)", out[2])

    def test_would_disarm_flip_printed_at_once_then_counted_and_imu_lines_are_silent(self):
        log = Log()
        for i in range(20):
            log.second(i, 200 + i, mode="LEAN")
            imu_lines(log, i, 5000 + 1000 * i)
            log.at(i + 0.9, imuref(i))
        for i in range(5, 9):
            log.at(i + 0.2, f"DBG EVT {5200 + 1000 * i} would-disarm why=flip tilt=46.0 rate=40 src=both trig=tilt "
                            f"tL=46.0 tR=47.2 rL=40 rR=41 mode=LEAN")
        log.at(12.5, "DBG EVT 17500 imu-state R o>z")
        out = self.run_watch(log)
        self.check_lines(out)
        self.assertEqual(len(out), 3, out)       # 200 DBG IMU lines and 20 DBG IMUREF lines print nothing
        self.assertEqual(out[0], "12:00:05 WOULD-DISARM flip, log-only build: NO disarm tilt=46.0 rate=40 src=both "
                                 "trig=tilt tL=46.0 tR=47.2 rL=40 rR=41 mode=LEAN")
        self.assertIn("IMU R out of the flip check: it reads all zeros", out[1])
        self.assertIn("WOULD-DISARM flip (no disarm) again ×3", out[2])

    def test_cop_jump_live_is_its_own_line(self):
        log = Log()
        log.second(0, 10, mode="LEAN")
        log.at(1.10, "DBG EVT 6110 cop-jump-live raw=799/872/604/743")
        log.second(1.2, 11, mode="LEAN")
        out = self.run_watch(log)
        self.check_lines(out)
        self.assertEqual(len(out), 1, out)
        self.assertIn("CoP jump, all channels live (no disarm) raw=799/872/604/743", out[0])
        self.assertNotIn("SENSOR FAULT", out[0])

    def test_would_disarm_printed_once_then_counted(self):
        log = Log()
        for i in range(14):
            log.second(i, 10 + i, mode="LEAN")
        for k in range(5):
            log.at(1.5 + k, f"DBG EVT {6500 + k * 1000} would-disarm why=cop-jump raw=749/817/0/791")
        out = self.run_watch(log)
        self.check_lines(out)
        self.assertEqual(len(out), 2, out)
        self.assertIn("WOULD-DISARM cop-jump, log-only build: NO disarm raw=749/817/0/791", out[0])
        self.assertIn("WOULD-DISARM cop-jump (no disarm) again ×4", out[1])

    def test_repeated_fault_counted_not_repeated(self):
        log = Log()
        for i in range(20):
            log.second(i, 100 + i)
        for k in range(4):
            log.at(2 + k * 0.7, f"DBG VFAULT id=26 code=1 name=OVER_VOLTAGE ms={k} imot=1.4 iin=-0.7 erpm=5396 "
                                f"duty=0.1 vin=58.3 fetC=30 n={k + 1} side=R")
            log.at(2.3 + k * 0.7, f"DBG VFAULT id=26 code=0 name=NONE ms={k} imot=0 iin=0 erpm=0 duty=0 vin=53 "
                                  f"fetC=30 n={k + 1} side=R")
        out = self.run_watch(log)
        self.check_lines(out)
        self.assertEqual(len(out), 2, out)
        self.assertIn("VESC R FAULT OVER_VOLTAGE (code 1)", out[0])
        self.assertIn("VESC R OVER_VOLTAGE again ×3", out[1])

    def test_boot_line_carries_stamp_and_battery(self):
        log = Log()
        log.second(0, 100)
        log.at(1.0, "TAP link down (no data for 5 s); retrying")
        log.at(10.0, "TAP link up on bt:x")
        log.at(11.0, "Mode: DISARM")
        log.at(11.01, "Setup successful, ready to drive.")
        for i in range(11, 20):
            log.second(i + 0.2, i - 10, stamp=None)
        log.at(15.3, "DBG BOOT stamp=2aed3e97 new=1 up=5")
        out = self.run_watch(log)
        self.check_lines(out)
        boot = [l for l in out if "booted" in l]
        self.assertEqual(len(boot), 1, out)
        self.assertIn("link up after 9 s; chair booted: firmware 2aed3e97 NEW (was 66c78576), DISARM, battery on",
                      boot[0])

    def test_quiet_when_nothing_happens(self):
        log = Log()
        for i in range(180):
            log.second(i, 100 + i)
        self.assertEqual(self.run_watch(log), [])


class FollowTest(TmpDir):
    def wait_for(self, out, text, secs=3.0):
        end = time.time() + secs
        while time.time() < end and not any(text in line for line in out):
            time.sleep(0.05)
        self.assertTrue(any(text in line for line in out), out)

    def test_follows_appends_and_a_tap_restart(self):
        path = self.path("current.csv")
        out = []
        w = chair_watch.Watch(out=out.append)
        th = threading.Thread(target=chair_watch.follow, args=(path, w, 0.05), daemon=True)
        th.start()
        now = chair_watch.wall_secs()
        time.sleep(0.3)                                       # no file yet: waits
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write(HEADER + "\n")
            f.write(f"{stamp(now)},DBG VFAULT id=2 code=5 name=OVER_TEMP_FET ms=1 imot=1 iin=1 erpm=1 "
                    "duty=0.1 vin=53.0 fetC=30 n=1 side=L\n")
        time.sleep(0.5)                                      # opened at the end: old lines ignored
        with open(path, "a", encoding="utf-8", newline="") as f:
            f.write(f"{stamp(now + 1)},DBG VFAULT id=26 code=4 name=ABS_OVER_CURRENT ms=1 imot=1 iin=1 erpm=1 "
                    "duty=0.1 vin=53.0 fetC=30 n=1 side=R\n")
        self.wait_for(out, "VESC R FAULT ABS_OVER_CURRENT")
        with open(path, "w", encoding="utf-8", newline="") as f:  # the tap restarts: file rewritten, shorter
            f.write(HEADER + "\n")
            f.write(f"{stamp(now + 2)},DBG VFAULT id=2 code=3 name=DRV ms=1 imot=1 iin=1 erpm=1 duty=0.1 "
                    "vin=53.0 fetC=30 n=1 side=L\n")
        self.wait_for(out, "VESC L FAULT DRV")
        self.assertFalse(any("OVER_TEMP_FET" in line for line in out), out)


# --------------------------------------------------------------------------- the real log

class RealLogReplayTest(TmpDir):
    """Slices of the 2026-12-01 tap log: the 19:28 bench run (CAL glitches during it) and the
    19:03 button-noise / rail-disarm window."""

    def unpack(self, name):
        src = os.path.join(DATA, name)
        dst = self.path(name[:-3])
        with gzip.open(src, "rb") as a, open(dst, "wb") as b:
            shutil.copyfileobj(a, b)
        return dst

    def test_bench_run_watch(self):
        path = self.unpack("2026-12-01-bench-1928.csv.gz")
        out = []
        chair_watch.replay(path, chair_watch.Watch(out=out.append))
        for line in out:
            self.assertRegex(line, r"^\d\d:\d\d:\d\d")
            self.assertLess(len(line), 160)
        text = "\n".join(out)
        self.assertIn("19:28:02 bench run started (21 steps)", text)
        self.assertIn("bench ended (19:28:02–19:29:04): completed in 62.4 s", text)
        self.assertIn("CAL glitches", text)
        self.assertIn("bench creep8", text)
        self.assertIn("restarted at ~19:27:2", text)        # the Teensy restarted while the link was down
        self.assertLess(len(out), 15)

        out = []
        chair_watch.replay(path, chair_watch.Watch(out=out.append, quiet_bench=True))
        glitch = [l for l in out if "glitches" in l]
        self.assertEqual(len(glitch), 1)
        self.assertIn("CAL glitches ×74", glitch[0])

    def test_bench_run_status(self):
        path = self.unpack("2026-12-01-bench-1928.csv.gz")
        args = argparse.Namespace(
            file=path, last=30, since="19:28:00", until="19:29:10", context=300, json=True, timing=False)
        t = time.perf_counter()
        S = chair_status.build(args)
        self.assertLess(time.perf_counter() - t, 2.0)
        g = [a for a in S["alerts"] if a["kind"] == "glitch"]
        self.assertEqual(g[0]["line"], "cal")
        self.assertEqual(g[0]["n"], 74)
        self.assertEqual(g[0]["bench_steps"]["creep8"], 23)
        self.assertEqual(S["activity"]["bench"]["state"], "finished")
        self.assertIn("completed in 62.4 s", S["activity"]["bench"]["headline"])
        self.assertEqual(S["firmware"]["stamp"], "66c78576")
        self.assertEqual(S["regen"]["limit"], 3.0)
        self.assertEqual(S["vesc_cfg"]["values"]["L"]["s_pid_min_erpm"], 300)
        self.assertLessEqual(len(chair_status.render(S).splitlines()), 40)

    def test_button_window(self):
        path = self.unpack("2026-12-01-buttons-1903.csv.gz")
        out = []
        chair_watch.replay(path, chair_watch.Watch(out=out.append))
        text = "\n".join(out)
        self.assertIn("19:03:42 safety brake ON (seat-empty); mode LEAN→DISARM (seat-empty)→LEAN (selected)→DISARM",
                      text)
        self.assertIn("SENSOR FAULT cop-jump", text)
        self.assertIn("CAL glitches", text)
        self.assertIn("LEAN glitches ×2", text)
        args = argparse.Namespace(
            file=path, last=40, since=None, until=None, context=300, json=True, timing=False)
        S = chair_status.build(args)
        kinds = {a["kind"] for a in S["alerts"]}
        self.assertTrue({"brake", "sensor-disarm", "glitch"} <= kinds, kinds)
        self.assertEqual(S["buttons"]["lines"]["cal"]["presses"], 1)


if __name__ == "__main__":
    unittest.main()
