"""brake_report.py, lowspeed_report.py and drag_asym.py on small synthetic tap logs.

Each test writes a log in the tap's format (laptop time, then the firmware line: the
20 Hz CSV row, DBG M, DBG VESC, DBG VFAULT, DBG EVT, DBG BAT/BATT, DBG BENCH) from a
simulated ride with known answers, and checks the numbers the tools report.

    python -X utf8 -m unittest discover -s tools/tests
"""
import contextlib
import gzip
import io
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import brake_report  # noqa: E402
import drag_asym  # noqa: E402
import drive_log as dl  # noqa: E402
import lowspeed_report  # noqa: E402

HEADER = ("host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,leftSmoothedRPM,"
          "rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,leftBoostCurrent,rightBoostCurrent,mode")
RPM_PER_MS = 60.0 / dl.CIRC_M     # wheel RPM per m/s (31.6)
T0 = 12 * 3600.0                  # log starts at 12:00:00
BOOT_MS = 100000


def stamp(t):
    t = T0 + t
    return f"{int(t // 3600):02d}:{int(t % 3600 // 60):02d}:{t % 60:06.3f}"


class Ride:
    """Collects tap lines; tick() writes one 20 Hz control tick (CSV row + DBG M)."""

    def __init__(self):
        self.lines = []

    def line(self, t, text):
        self.lines.append((t, text))

    def tick(self, t, mode="LEAN", tgt=(0, 0), cmd=None, act=(0, 0), cur=(0, 0), iin=(0, 0)):
        ms = BOOT_MS + round(t * 1000)
        cmd = tgt if cmd is None else cmd
        self.line(t, f"{ms},800,500,400,600,2300,900,0.0000,0.0000,{tgt[0]:.4f},{tgt[1]:.4f},{cmd[0]:.4f},"
                     f"{cmd[1]:.4f},0,{act[0]:.4f},{act[1]:.4f},0.0000,0.0000,{mode}")
        self.line(t + 0.002, f"DBG M {ms} {cur[0]:.1f} {cur[1]:.1f} 0.100 0.100 {iin[0]:.1f} {iin[1]:.1f} "
                             f"{cmd[0]:.1f} {cmd[1]:.1f} 0 0 0 0 0.0 0.0 4.92")

    def vesc(self, t, vin, iin=0.0, ipk=0.0):
        for vid, side in ((2, "L"), (26, "R")):
            self.line(t + 0.01, f"DBG VESC id={vid} age=10 frames=1000 erpm=0 current=0.0 duty=0.000 fetC=25.0 "
                                f"vin={vin:.1f} motC=-78.0 iin={iin:.1f} ipk={ipk:.1f} iinpk={iin:.1f} ah=0.1/0.0 "
                                f"wh=5.0/0.8 tach=1000 pid=0.0 ages=10/10/10/10/100 side={side}")

    def fault(self, t, side, code, name, vin=53.0):
        vid = 2 if side == "L" else 26
        self.line(t + 0.005, f"DBG VFAULT id={vid} code={code} name={name} ms={BOOT_MS + round(t * 1000)} "
                             f"imot=-10.00 iin=-3.00 erpm=2000 duty=0.200 vin={vin:.1f} fetC=25.0 n=1 side={side}")

    def write(self, path):
        text = HEADER + "\n" + "".join(f"{stamp(t)},{x}\n" for t, x in sorted(self.lines, key=lambda p: p[0]))
        if path.endswith(".gz"):
            with gzip.open(path, "wt", encoding="utf-8", newline="") as f:
                f.write(text)
        else:
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write(text)
        return path


def stop_ride(ride, start=0.0, v0=2.0, decel=1.0, sign=1, mode="LEAN", trip=False, abs_fault=False, bat=False,
              lim=True, cruise=3.0):
    """Cruise at v0 m/s, then the command drops to zero and the wheels slow at `decel` m/s^2."""
    rpm0 = v0 * RPM_PER_MS
    stop_t = start + cruise
    end = stop_t + v0 / decel + 2.0
    if lim:
        ride.line(start + 0.5, f"DBG BATT {BOOT_MS + round((start + 0.5) * 1000)} lim=3.0 rbL=3.0 rbR=3.0 "
                               "iinMinL=-0.1 iinMinR=-0.1 vinMaxL=53.0 vinMaxR=53.0 vmin2s=53.0 trips=0")
    n = 0
    while start + n * 0.05 <= end + 1e-9:
        t = start + n * 0.05
        n += 1
        if t < stop_t:
            v, tgt, cur, iin = rpm0, rpm0, (5.0, 5.0), (0.2, 0.2)
        else:
            v = max(0.0, rpm0 - decel * RPM_PER_MS * (t - stop_t))
            tgt = 0.0
            cur, iin = ((-10.0, -10.0), (-3.0, -3.0)) if v > 0 else ((0.0, 0.0), (0.0, 0.0))
            if trip and t >= stop_t + 1.0 and v > 0:
                cur, iin = (0.0, 0.0), (0.0, 0.0)
        a = sign * v
        ride.tick(t, mode, tgt=(sign * tgt, sign * tgt), cmd=(sign * max(0.0, v - 50) if t >= stop_t else a,) * 2,
                  act=(a, a), cur=cur, iin=iin)
        if bat:
            ride.line(t + 0.003, f"DBG BAT {BOOT_MS + round(t * 1000)} 53.2 53.2 {iin[0] - 1:.1f} {iin[1] - 1:.1f} "
                                 f"{cur[0]:.1f} {cur[1]:.1f}")
    for k in range(int(end - start) + 1):
        t = start + k + 0.5
        during = stop_t <= t <= stop_t + v0 / decel
        ride.vesc(t, 53.6 if during else 53.0, iin=-3.0 if during else 0.1)
    if trip:
        ride.vesc(stop_t + 1.0, 57.4, iin=0.0)
        ride.fault(stop_t + 1.0, "L", 1, "OVER_VOLTAGE", vin=57.2)
        ride.fault(stop_t + 1.02, "R", 1, "OVER_VOLTAGE", vin=57.3)
        ride.fault(stop_t + 1.6, "L", 0, "NONE")
    if abs_fault:
        ride.fault(stop_t + 1.0, "R", 4, "ABS_OVER_CURRENT")
        ride.fault(stop_t + 1.5, "R", 0, "NONE")
    return stop_t


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def path(self, name="ride.csv"):
        return os.path.join(self.tmp, name)

    def run_tool(self, mod, *argv):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = mod.main(list(argv))
        return code, out.getvalue()


class BrakeReportTest(Base):
    def rows(self, ride, **kw):
        log = dl.Log(ride.write(self.path()), **kw)
        rows, skipped, hidden, lines = brake_report.report(log)
        return log, rows, skipped, lines

    def test_regen_limited_stop(self):
        ride = Ride()
        stop_ride(ride)
        log, rows, _, _ = self.rows(ride)
        self.assertEqual(len(rows), 1)
        r = rows[0]
        self.assertEqual((r["trigger"], r["mode"], r["why"]), ("cmd", "LEAN", "still"))
        self.assertEqual(log.wall(r["T0"]), "12:00:03.0")
        self.assertAlmostEqual(r["top"], 2.0, places=2)
        self.assertAlmostEqual(r["v0L"], 2.0, places=2)
        self.assertAlmostEqual(r["t5"], 1.9, delta=0.06)        # 5% of 2 m/s = 0.1 m/s at 1.9 s
        self.assertAlmostEqual(r["still"], 1.95, delta=0.06)    # both under 3 RPM (0.095 m/s)
        self.assertAlmostEqual(r["dist"], 2.0, delta=0.08)      # v^2 / 2a
        self.assertAlmostEqual(r["dec_mean"], 1.0, delta=0.1)
        self.assertAlmostEqual(r["dec_pk"], 1.0, delta=0.15)
        self.assertAlmostEqual(r["dLR"], 0.0, places=3)
        self.assertEqual((r["imotL"], r["iinL"], r["iinT"]), (-10.0, -3.0, -6.0))
        self.assertEqual(r["lim"], -3.0)
        self.assertTrue(r["pin"])
        self.assertAlmostEqual(r["vrest"], 53.0)
        self.assertAlmostEqual(r["jump"], 0.6, places=3)
        self.assertEqual((r["faults"], r["coast"], r["trip"]), ([], {}, ""))

    def test_pack_trip_signature(self):
        ride = Ride()
        stop_ride(ride, trip=True)
        _, rows, _, lines = self.rows(ride)
        r = rows[0]
        self.assertTrue(r["trip"].startswith("TRIP"), r["trip"])
        for part in ("V", "OV", "coastLR"):
            self.assertIn(part, r["trip"])
        self.assertGreaterEqual(r["vmax"], 57.2)
        self.assertEqual(set(r["coast"]), {"L", "R"})
        self.assertIn("FAULT OVER_VOLTAGE L", lines[1])

    def test_abs_fault_is_a_fault_not_a_trip(self):
        ride = Ride()
        stop_ride(ride, abs_fault=True)
        _, rows, _, lines = self.rows(ride)
        r = rows[0]
        self.assertEqual([f[3] for f in r["faults"]], ["ABS_OVER_CURRENT"])
        self.assertEqual(r["trip"], "")
        self.assertIn("FAULT ABS_OVER_CURRENT R +1.0s", lines[1])

    def test_hand_pushed_disarm_roll_is_skipped(self):
        ride = Ride()
        t = 0.0
        while t <= 5.0:
            v = 2.0 * RPM_PER_MS if t < 2 else max(0.0, 2.0 * RPM_PER_MS * (1 - (t - 2) / 1.5))
            ride.tick(t, "DISARM", tgt=(0, 0), act=(v, v))
            t += 0.05
        log = dl.Log(ride.write(self.path()))
        rows, skipped, _, _ = brake_report.report(log)
        self.assertEqual((len(rows), skipped), (0, 1))
        rows, skipped, _, _ = brake_report.report(log, all_modes=True)
        self.assertEqual((len(rows), rows[0]["trigger"]), (1, "whl"))

    def test_reverse_stop(self):
        ride = Ride()
        stop_ride(ride, sign=-1)
        _, rows, _, _ = self.rows(ride)
        r = rows[0]
        self.assertEqual(r["d"], -1)
        self.assertAlmostEqual(r["top"], 2.0, places=2)
        self.assertAlmostEqual(r["dist"], 2.0, delta=0.08)
        self.assertEqual(r["imotL"], -10.0)             # braking current stays negative going backwards

    def test_high_rate_battery_line(self):
        ride = Ride()
        stop_ride(ride, bat=True)
        log, rows, _, _ = self.rows(ride)
        self.assertGreater(log.rates()["bat"], 15)
        self.assertEqual(rows[0]["iinL"], -4.0)           # DBG BAT's -4.0 beats DBG M's -3.0
        notes, _ = brake_report.data_notes(log)
        self.assertTrue(any("DBG BAT" in n for n in notes))

    def test_since_on_gzip_and_cli(self):
        ride = Ride()
        stop_ride(ride, start=0.0)
        stop_ride(ride, start=10.0, lim=False)
        path = ride.write(self.path("ride.csv.gz"))
        code, text = self.run_tool(brake_report, "--file", path)
        self.assertEqual(code, 0)
        self.assertIn("2 stops listed", text)
        self.assertIn("bus voltage is only", text)          # 1 Hz voltage gets the warning
        code, text = self.run_tool(brake_report, "--file", path, "--since", "12:00:09")
        self.assertIn("1 stops listed", text)
        self.assertIn("12:00:13.0", text)

    def test_html(self):
        ride = Ride()
        stop_ride(ride, trip=True)
        chart = self.path("chart.html")
        code, text = self.run_tool(brake_report, "--file", ride.write(self.path()), "--html", chart)
        self.assertEqual(code, 0)
        with open(chart, encoding="utf-8") as f:
            page = f.read()
        self.assertIn("<title>Brake report</title>", page)
        self.assertIn("OVER_VOLTAGE", page)
        self.assertIn('"Bus voltage (V)"', page)

    def test_no_stops(self):
        ride = Ride()
        for n in range(40):
            ride.tick(n * 0.05)
        code, text = self.run_tool(brake_report, "--file", ride.write(self.path()))
        self.assertEqual(code, 0)
        self.assertIn("No stops", text)


def low_ride(ride):
    """Rest, a start to 10 RPM (command slewed at 20 RPM/s, wheel 0.1 s behind it), a stop,
    a spin in place, and a creep inside the dead band."""
    def run(t0, t1, f):
        n = 0
        while t0 + n * 0.05 <= t1 + 1e-9:
            t = t0 + n * 0.05
            ride.tick(t, **f(t))
            n += 1

    ramp = lambda t: min(10.0, 20.0 * max(0.0, t))  # noqa: E731
    run(0.0, 1.95, lambda t: {})
    run(2.0, 5.95, lambda t: {"tgt": (10, 10), "cmd": (ramp(t - 2),) * 2, "act": (ramp(t - 2.1),) * 2, "cur": (2, 2)})
    run(6.0, 7.95, lambda t: {"act": (max(0.0, 10 - 40 * (t - 6)),) * 2})
    run(8.0, 10.95, lambda t: {"tgt": (8, -8), "act": (8, -6), "cur": (2, -2)})
    run(11.0, 11.95, lambda t: {})
    run(12.0, 14.95, lambda t: {"tgt": (4, 4)})


class LowSpeedReportTest(Base):
    def test_start_stop_spin_deadband(self):
        ride = Ride()
        low_ride(ride)
        log = dl.Log(ride.write(self.path()))
        st, sp, sg, nudges = lowspeed_report.report(log)
        self.assertEqual(len(st), 2)
        s = st[0]
        self.assertEqual((log.wall(s["T0"]), s["kind"]), ("12:00:02.0", "fwd"))
        self.assertAlmostEqual(s["cmd_db"], 0.30, delta=0.001)   # 20 RPM/s reaches 5.16 RPM at 0.26 s
        self.assertAlmostEqual(s["move"], 0.20, delta=0.001)     # wheel 0.1 s behind, over 1 RPM
        self.assertAlmostEqual(s["act_db"], 0.40, delta=0.001)
        self.assertAlmostEqual(s["ovs"], 0.0, delta=0.5)
        self.assertEqual(st[1]["kind"], "spin")
        self.assertEqual(nudges, 1)                              # the 4 RPM creep never leaves the dead band
        self.assertEqual(len(sp), 1)
        self.assertAlmostEqual(sp[0]["v0"], 10.0)
        self.assertAlmostEqual(sp[0]["still"], 0.25, delta=0.001)
        kinds = [r["kind"] for r in sg]
        self.assertEqual(kinds, ["creep", "spin", "creep"])
        creep, spin, dead = sg
        self.assertEqual(creep["lagC"], 100)
        self.assertIsNone(creep["lagT"])                         # a constant target has nothing to line up
        # The wheel trails the 20 RPM/s ramp by 0.1 s: 2 RPM off for 0.5 s of the 4 s -> RMS ~0.7.
        self.assertAlmostEqual(creep["errCL"], 0.7, delta=0.1)
        self.assertAlmostEqual(spin["spinL"], 8.0)
        self.assertAlmostEqual(spin["spinR"], 6.0)
        self.assertAlmostEqual(spin["drift"], 1.0 / RPM_PER_MS * 2.95 * 100, delta=0.5)
        self.assertAlmostEqual(dead["dbcmd"], 2.95, delta=0.06)  # 4 RPM command: inside the dead band
        self.assertAlmostEqual(dead["errTL"], 4.0)

    def test_cli(self):
        ride = Ride()
        low_ride(ride)
        chart = self.path("low.html")
        code, text = self.run_tool(lowspeed_report, "--file", ride.write(self.path()), "--html", chart)
        self.assertEqual(code, 0)
        for part in ("STARTS (2)", "STOPS from under 25 RPM (1)", "SEGMENTS", "SUMMARY", "spin 1"):
            self.assertIn(part, text)
        self.assertTrue(os.path.exists(chart))


class DragAsymTest(Base):
    def bench(self, ride, t0, rpm, il, ir, secs=4.0):
        ride.line(t0, f"DBG BENCH {BOOT_MS + round(t0 * 1000)} begin steps=1")
        n = 0
        while n * 0.05 <= secs:
            t = t0 + n * 0.05
            ride.tick(t, "DISARM", tgt=(0, 0), cmd=(rpm, rpm), act=(rpm, rpm), cur=(il, ir))
            n += 1
        ride.line(t0 + secs + 0.01, f"DBG BENCH {BOOT_MS + round((t0 + secs) * 1000)} done")

    def test_bench_left_draws_more(self):
        ride = Ride()
        self.bench(ride, 0.0, 30.0, 1.3, 1.0)
        self.bench(ride, 5.0, -15.0, 1.3, 1.0)            # reverse: currents are power-signed, still positive
        # Turning (speeds 40% apart) with a wild current: must be ignored.
        n = 0
        while n * 0.05 <= 3.0:
            ride.tick(10.0 + n * 0.05, "LEAN", tgt=(30, 18), act=(30, 18), cur=(9.0, 1.0))
            n += 1
        log = dl.Log(ride.write(self.path()))
        res = drag_asym.analyse(log)
        self.assertEqual(set(res), {"bench"})
        b = res["bench"]
        self.assertAlmostEqual(b["ratio"], 1.3, places=6)
        self.assertEqual({x["lo"] for x in b["bins"]}, {12, 24})
        self.assertIn("bench: left draws 30% more", drag_asym.headline("bench", b))
        code, text = self.run_tool(drag_asym, "--file", log.path)
        self.assertIn("left draws 30% more", text)

    def test_no_difference_and_reports_flag(self):
        ride = Ride()
        self.bench(ride, 0.0, 30.0, 1.0, 1.0)
        path = ride.write(self.path())
        code, text = self.run_tool(brake_report, "--file", path, "--asym")
        self.assertEqual(code, 0)
        self.assertIn("DRAG ASYMMETRY", text)
        self.assertNotIn("draws", text.split("DRAG ASYMMETRY")[1].split("\n")[1])
        code, text = self.run_tool(lowspeed_report, "--file", path, "--asym")
        self.assertIn("bench:", text)


if __name__ == "__main__":
    unittest.main()
