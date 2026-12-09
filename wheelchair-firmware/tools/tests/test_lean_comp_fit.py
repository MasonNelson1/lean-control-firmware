"""lean_comp_fit.py: the log reader, the least-squares core, and every estimator
against a simulated chair and rider whose false-lean gains are known.

    python -X utf8 -m unittest tools/tests/test_lean_comp_fit.py

What these pin down is what docs/AUTO-LEAN-COMP.md claims: the sit-still fit
recovers known gains; the naive fit is fooled by the loop; ordinary riding (arx)
ranks riders by turn gain but not by braking or launch; the firmware dither
recovers the turn gain.
"""
import contextlib
import io
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import lean_comp_fit as L  # noqa: E402

TRUTH = (0.4, 0.25, 0.6)


def sim(**kw):
    return L.tracks(L.read_tap(L.simulate(**kw)))


class Core(unittest.TestCase):
    def test_solve(self):
        A = [[4.0, 1.0, 0.0], [1.0, 3.0, 1.0], [0.0, 1.0, 2.0]]
        x = L.solve(A, [1.0, 2.0, 3.0], ridge=0.0)
        for row, b in zip(A, [1.0, 2.0, 3.0]):
            self.assertAlmostEqual(sum(r * v for r, v in zip(row, x)), b, places=9)

    def test_fade(self):
        self.assertEqual(L.fade(0.1), 0.0)
        self.assertAlmostEqual(L.fade(0.35), 0.5)
        self.assertEqual(L.fade(2.0), 1.0)

    def test_boots_follow_restarts_and_ignore_one_garbled_number(self):
        b = L._Boots()
        clock = 12 * 3600.0
        self.assertEqual(b(100000, clock), 0)
        self.assertEqual(b(100050, clock + 0.05), 0)
        self.assertIsNone(b(9999999, clock + 0.1))      # a garbled millis: dropped
        self.assertEqual(b(100150, clock + 0.15), 0)
        # A restart: millis back near zero, confirmed by three lines in a row.
        got = [b(2000 + 50 * k, clock + 30 + 0.05 * k) for k in range(4)]
        self.assertEqual(got[:2], [None, None])
        self.assertEqual(got[2:], [1, 1])


class Reader(unittest.TestCase):
    LOG = [
        "host_time,time_ms,F,B,L,R,total,userWeight,speed,turn,leftTargetRPM,rightTargetRPM,leftSmoothedRPM,"
        "rightSmoothedRPM,stopped,leftActualRPM,rightActualRPM,leftBoostCurrent,rightBoostCurrent,mode",
        "12:00:00.000,** Neutral centre of pressure x=0.15 y=-1.05 in (load 1783) **",
        "12:00:00.010,100000,1,2,3,4,1000,650,0.5,0.1,0,0,0,0,0,30.00,32.00,0,0,LEAN",
        "12:00:00.011,DBG COP 100000 0.10 -1.20 0.00 0.00 1000",
        "12:00:00.012,DBG BLC 100000 -1.50 0.30 -1.20 -1.50 0.40 0.10 0.20",
        "12:00:00.013,DBG SLIP 100000 0.10 0.12 0.14 5 6 0.00 0.00 1.0 1.0",
        "12:00:00.060,DBG COP 100050 0.11 -1.1",   # clipped by the radio: not a whole line
        "12:00:00.061,100050,1,2,3,4,1000,650,0.5,0.1,0,0,0,0,0,31.00,33.00,0,0,LEAN",
    ]

    def test_lines_merge_on_firmware_time(self):
        r = L.read_tap(self.LOG)
        s = r.samples[(0, 100000)]
        self.assertEqual(s.mode, "LEAN")
        self.assertEqual((s.rpmL, s.rpmR), (30.0, 32.0))
        self.assertEqual((s.x, s.y, s.total), (0.1, -1.2, 1000.0))
        self.assertEqual((s.a, s.shift, s.alat), (-1.5, 0.3, 0.4))
        self.assertEqual((s.yawL, s.yawR), (0.12, 0.14))
        self.assertIsNone(r.samples[(0, 100050)].y)
        self.assertEqual(r.neutrals, [(12 * 3600.0, 0.15, -1.05, 1783)])

    def test_track_derives_speed_acceleration_and_lateral(self):
        more = [f"12:00:{0.11 + 0.05 * k:06.3f},{100100 + 50 * k},1,2,3,4,1000,650,0.5,0.1,0,0,0,0,0,"
                f"{32 + k:.2f},{34 + k:.2f},0,0,LEAN" for k in range(30)]
        t = L.tracks(L.read_tap(self.LOG + more))[0]
        self.assertAlmostEqual(t.v[0], 31.0 * L.MPS_PER_RPM)
        self.assertAlmostEqual(t.araw[1], 1.0 * L.MPS_PER_RPM / 0.05)
        self.assertAlmostEqual(t.alat[0], t.v[0] * 0.13)   # gyro mean, not the wheels
        self.assertEqual(t.a[0], -1.5)                     # the firmware's own estimate where logged


class Estimators(unittest.TestCase):
    def assertNear(self, got, want, rel):
        self.assertLessEqual(abs(got - want), rel * want, f"{got:.3f} vs {want:.3f}")

    def test_still_recovers_known_gains_whatever_the_comp_in_force(self):
        for body in (TRUTH, (0.15, 0.1, 0.3), (0.8, 0.5, 1.0)):
            for comp in ((0.2, 0.2, 0.235), (0.0, 0.0, 0.0)):
                g = L.still_gains(sim(still=True, seconds=180, body=body, comp=comp))
                for k, want in zip(("brake", "launch", "turn"), body):
                    self.assertNear(g[k], want, 0.1)

    def test_naive_is_fooled_by_the_loop(self):
        g = L.naive_gains(L.naive_blocks(sim()))
        self.assertLess(g["brake"], 0.0)          # truth +0.40: the wrong sign
        self.assertLess(g["turn"], 0.5 * TRUTH[2])

    def test_arx_ranks_riders_by_turn(self):
        light = L.arx_fast_gains(L.arx_blocks(sim(body=(0.15, 0.15, 0.3)), "a", iv=False))
        heavy = L.arx_fast_gains(L.arx_blocks(sim(body=(0.6, 0.4, 1.2)), "a", iv=False))
        self.assertGreater(heavy["turn"], 3 * light["turn"])
        self.assertGreater(heavy["turn"], 0.6 * 1.2)
        self.assertLess(heavy["turn"], 1.2 * 1.2)

    def test_dither_recovers_turn(self):
        g = L.dither_gains(L.dither_blocks(sim(dither=(0.25, 0.3))))
        self.assertNear(g["turn"], TRUTH[2], 0.25)

    def test_in_force_brake_is_read_back(self):
        self.assertAlmostEqual(L.in_force_brake(sim(comp=(0.2, 0.2, 0.235))), 0.2, delta=0.02)

    def test_propose_moves_at_most_one_step(self):
        self.assertAlmostEqual(L.propose(1.5, 0.1), 0.2)
        self.assertAlmostEqual(L.propose(1.5, 0.25, "turn"), 0.3)   # the firmware cap
        self.assertAlmostEqual(L.propose(0.25, 0.3), 0.25)
        self.assertIsNone(L.propose(float("nan"), 0.3))


class Cli(unittest.TestCase):
    def test_report_on_a_logged_sit_still_run(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "sim.csv")
            with open(path, "w", encoding="utf-8") as f:
                f.write("\n".join(L.simulate(still=True, seconds=120)) + "\n")
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(L.main([path, "--current", "0.2,0.2,0.235", "--rounds", "10"]), 0)
            text = out.getvalue()
            self.assertIn("still (rider sat still, REMOTE)", text)
            self.assertIn("next ride (max step 0.1)", text)
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(L.main([path, "--riders"]), 0)
            self.assertIn("no calibrations", out.getvalue())


if __name__ == "__main__":
    unittest.main()
