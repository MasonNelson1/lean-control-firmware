"""tools/lean_replay.py and tools/lean_replay/lean_replay.cpp: the open-loop lean replay.

Synthetic rides (a calibration, then leans held still) check the replay against the lean math
worked out by hand, and that every replay-only option is off unless asked for. When the chair's
real SD logs are on this laptop, LEAN0022 must also reproduce what the firmware logged.
Needs the native-test compiler (zig on Windows); skipped without one.

    python -X utf8 -m unittest tools.tests.test_lean_replay
"""
import csv
import math
import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
import lean_replay as lr  # noqa: E402
import run_tests  # noqa: E402
import sd_decode  # noqa: E402

# The chair's real logs are not in git: this checkout's logs/sd, else the main clone's.
REAL_LOG = os.environ.get("LEAN_REPLAY_LOG") or next(
    (p for p in (os.path.join(ROOT, "logs", "sd", "LEAN0022.csv"),
                 os.path.expanduser("~/Projects/LEAN-Codebase/wheelchair-firmware/logs/sd/LEAN0022.csv"))
     if os.path.exists(p)), "")
EMPTY = [391, 406, 427, 400]
NEUTRAL = (-0.3, -2.7)


def cop_of(raw):
    f = [max(0, r - e) for r, e in zip(raw, EMPTY)]
    t = sum(f)
    return (sum(a * p[0] for a, p in zip(f, lr.CORNERS)) / t, sum(a * p[1] for a, p in zip(f, lr.CORNERS)) / t)


def write_ride(folder, name, poses, stamp="d655fff7"):
    """A LEAN ride: calibrate at NEUTRAL at 1.0 s, then each (seconds, dx, dy, rpm) pose held
    for its seconds, sampled every 20 ms with fresh VESC frames. Returns the csv path."""
    floors = lr.floors_for(NEUTRAL, EMPTY)
    rows, t = [], 500
    plan = [(0.9, 0.0, 0.0, 0.0)] + list(poses)
    for seconds, dx, dy, rpm in plan:
        raw = [int(x) for x in lr.floors_for((NEUTRAL[0] + dx, NEUTRAL[1] + dy), EMPTY)]
        for _ in range(int(round(seconds * 50))):
            x, y = cop_of(raw)
            row = {c: 0 for c in sd_decode.COLUMNS}
            row.update({"time_ms": t, "mode": "LEAN", "rawF": raw[0], "rawB": raw[1], "rawL": raw[2], "rawR": raw[3],
                        "rpmL": rpm, "rpmR": rpm, "ageL": 3, "ageR": 3, "copX": x, "copY": y,
                        "copDx": x - NEUTRAL[0], "copDy": y - NEUTRAL[1], "yawL": "nan", "yawR": "nan",
                        "seated": 1, "stopped": int(t < 1300), "rpmDrive": 1})  # stopped until calibrated
            rows.append(row)
            t += 20
    path = os.path.join(folder, name + ".csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=sd_decode.COLUMNS)
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(folder, name + ".tap.csv"), "w", encoding="utf-8") as f:
        f.write(sd_decode.TAP_HEADER + "\n")
        f.write(f"00:00:00.000,SD FILE name={name}.BIN stamp={stamp} file=1 boot=1 part=0\n")
        f.write("00:00:00.100,Knobs: speed 3/4 (3.69 m/s, raw 2012), profile 1/4 (raw 713)\n")
        f.write(f"00:00:01.000,** Calibrated (20 samples): floor F={floors[0]} B={floors[1]} L={floors[2]} "
                f"R={floors[3]} **\n")
        f.write("00:00:01.300,DBG EVT 1300 btn cal up\n")
    return path


def actual_dy(dy):
    """The pose's forward offset as the replay sees it: integer raw readings, both for the
    pose and for the calibration that set the neutral."""
    neutral = cop_of([int(v) for v in lr.floors_for(NEUTRAL, EMPTY)])
    pose = cop_of([int(v) for v in lr.floors_for((NEUTRAL[0], NEUTRAL[1] + dy), EMPTY)])
    return pose[1] - neutral[1]


def expected_speed(dy, reach, deadzone=0.25, exponent=2.0):
    dy = actual_dy(dy)
    beyond = abs(dy) - deadzone
    if beyond <= 0:
        return 0.0
    return math.copysign(min(beyond / (reach - deadzone), 1.0) ** exponent, dy)


@unittest.skipUnless(run_tests.pick_compiler(None)[0], "needs the native-test compiler (uv tool install ziglang)")
class ReplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exe = lr.build(historical=True)
        cls.tmp = tempfile.TemporaryDirectory()
        cls.dir = cls.tmp.name

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def replay(self, ride, **overrides):
        return lr.run(self.exe, ride, {k: str(v) for k, v in overrides.items()}, self.dir)

    def at(self, ride, rep, ms):
        i = min(range(len(ride.t)), key=lambda k: abs(ride.t[k] - ms))
        return rep[i]

    def test_events_and_settings_come_from_the_log(self):
        ride = lr.Ride(write_ride(self.dir, "EVT1", [(1.0, 0.0, -0.7, 0.0)]))
        kinds = [e[1] for e in ride.events]
        self.assertEqual(kinds, ["K", "C", "E"])
        self.assertEqual(ride.settings["reachBack"], "1.59")  # the seed of d655fff7 did not stick (see RIDE_SETTINGS)
        self.assertEqual(ride.settings["frameLag"], "2.5")
        self.assertEqual(ride.synthesized, [])

    def test_back_lean_follows_the_firmware_math(self):
        ride = lr.Ride(write_ride(self.dir, "BACK", [(1.0, 0.0, -0.7, 0.0)]))
        rep = self.replay(ride, breakaway=0)  # the hold would zero a still chair's small ask
        r = self.at(ride, rep, 2300)
        self.assertAlmostEqual(r["speed"], expected_speed(-0.7, 1.59), delta=0.003)
        self.assertAlmostEqual(r["turn"], 0.0, delta=0.003)
        self.assertAlmostEqual(r["targetL"], r["speed"] * lr.FULL_RPM, delta=0.1)
        rep = self.replay(ride, breakaway=0, reachBack=1.2)
        self.assertAlmostEqual(self.at(ride, rep, 2300)["speed"], expected_speed(-0.7, 1.2), delta=0.003)

    def test_reverse_curve_and_cap_are_replay_only_and_off_by_default(self):
        ride = lr.Ride(write_ride(self.dir, "REV", [(1.0, 0.0, -0.7, 0.0), (1.0, 0.0, 0.9, 0.0)]))
        base = self.replay(ride, breakaway=0)
        for r in base:
            self.assertEqual(r["speed"], r["speedFw"])  # nothing replay-only touched the firmware's command
        lin = self.replay(ride, breakaway=0, revKnee="0.5,0.5")
        self.assertAlmostEqual(self.at(ride, lin, 2300)["speed"], expected_speed(-0.7, 1.59, exponent=1.0), delta=0.003)
        # forward leans keep the forward curve
        self.assertAlmostEqual(self.at(ride, lin, 3300)["speed"], self.at(ride, base, 3300)["speed"], delta=1e-4)
        cap = self.replay(ride, breakaway=0, revKnee="0.5,0.5", revMax=0.2)
        self.assertAlmostEqual(self.at(ride, cap, 2300)["speed"], -0.2, delta=1e-4)
        self.assertAlmostEqual(self.at(ride, cap, 2300)["cmdL"], -0.2, delta=1e-3)

    def test_standstill_hold_zeroes_a_small_ask(self):
        ride = lr.Ride(write_ride(self.dir, "HOLD", [(1.0, 0.0, -0.45, 0.0), (1.0, 0.0, -1.2, 0.0)]))
        rep = self.replay(ride, breakaway=0.1)
        small, big = self.at(ride, rep, 2300), self.at(ride, rep, 3300)
        self.assertLess(abs(small["cmdL"]), 0.1)
        self.assertEqual(small["held"], 1.0)
        self.assertEqual(small["targetL"], 0.0)
        self.assertEqual(big["held"], 0.0)
        self.assertLess(big["targetL"], -0.1 * lr.FULL_RPM)
        off = self.replay(ride, breakaway=0)
        self.assertLess(self.at(ride, off, 2300)["targetL"], -0.5)

    def test_side_smoothing_steadies_the_forward_command_in_a_full_side_lean(self):
        poses = []
        for k in range(10):  # full right lean, forward lean flicking between two levels every 0.1 s
            poses.append((0.1, 2.2, 1.4 if k % 2 else 0.3, 0.0))
        ride = lr.Ride(write_ride(self.dir, "SIDE", poses))
        raw = self.replay(ride, breakaway=0)
        smooth = self.replay(ride, breakaway=0, sideTau=0.15)
        window = [i for i, t in enumerate(ride.t) if 1500 <= t <= 2400]
        spread = lambda rep: max(rep[i]["speed"] for i in window) - min(rep[i]["speed"] for i in window)  # noqa: E731
        self.assertGreater(spread(raw), 0.2)
        self.assertLess(spread(smooth), 0.6 * spread(raw))
        for i in window:
            self.assertGreaterEqual(abs(raw[i]["turn"]), 0.99)

    def test_lost_calibration_is_made_up_from_the_logged_neutral(self):
        path = write_ride(self.dir, "LOST", [(1.0, 0.0, -0.7, 0.0)])
        with open(path.replace(".csv", ".tap.csv"), encoding="utf-8") as f:
            lines = [ln for ln in f if "Calibrated" not in ln and "cal up" not in ln]
        with open(path.replace(".csv", ".tap.csv"), "w", encoding="utf-8") as f:
            f.writelines(lines)
        ride = lr.Ride(path)
        self.assertEqual([e[1] for e in ride.synthesized], ["C", "E"])
        rep = self.replay(ride, breakaway=0)
        self.assertAlmostEqual(self.at(ride, rep, 2300)["speed"], expected_speed(-0.7, 1.59), delta=0.005)

    def test_floors_for_round_trip(self):
        for point in [(-0.3, -2.7), (1.5, 0.5), (-2.0, -3.5)]:
            x, y = cop_of([int(v) for v in lr.floors_for(point, EMPTY)])
            self.assertAlmostEqual(x, point[0], delta=0.01)
            self.assertAlmostEqual(y, point[1], delta=0.01)

    def test_parse_sweep(self):
        combos = lr.parse_sweep(["revKnee=off,0.5:0.4", "reachBack=1.35,1.2"])
        self.assertEqual(len(combos), 4)
        self.assertIn({"revKnee": "0.5,0.4", "reachBack": "1.2"}, combos)

    def test_unknown_setting_is_refused(self):
        ride = lr.Ride(write_ride(self.dir, "BAD", [(0.2, 0.0, 0.0, 0.0)]))
        with self.assertRaises(SystemExit):
            self.replay(ride, notASetting=1)
        with self.assertRaises(SystemExit):
            self.replay(ride, reachBack=0.5)  # below lean::MinReach: the firmware refuses it

    @unittest.skipUnless(os.path.exists(REAL_LOG), "the chair's SD logs are not on this laptop")
    def test_real_ride_reproduces_the_logged_commands(self):
        ride = lr.Ride(REAL_LOG)
        m = lr.match_report(ride, self.replay(ride))
        self.assertGreater(m["speed"]["within"], 0.95)
        self.assertGreater(m["turn"]["within"], 0.95)
        self.assertGreater(m["targetL"]["within"], 0.95)
        self.assertGreater(m["targetR"]["within"], 0.95)


if __name__ == "__main__":
    unittest.main()
