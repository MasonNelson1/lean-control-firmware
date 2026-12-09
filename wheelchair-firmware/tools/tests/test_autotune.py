"""tools/autotune: the search rule, rep finding and scoring, profiles, the DBG SET line,
the REMOTE script and its dead man, and the fits on the script.

    python -X utf8 -m unittest tools/tests/test_autotune.py

The search is checked on a synthetic bowl (residual = value - truth): it converges from
below, never steps more than 0.05, halves on a sign flip, stops inside the noise, rolls
back on a runaway (the second one), and reports a firmware cap instead of calling it tuned.
The reps are checked on a small simulated chair (autotune/sim.py) whose body gain is
known: that checks the plumbing and the residual's sign, not that the gains suit a person.
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from autotune import fits, gains, profiles, remote, reps, search, sim  # noqa: E402

TURN = gains.gain("turn")


def bowl(truth, start=0.0, noise=0.0, seed=1, g=TURN, **kw):
    return search.simulate_bowl(g, truth, start=start, noise=noise, seed=seed, **kw)


class Search(unittest.TestCase):
    def test_converges_on_a_bowl_from_below(self):
        for seed in range(1, 8):
            s, path = bowl(0.2, noise=0.02, seed=seed)
            self.assertEqual(s.status, "converged", (seed, path, s.why))
            self.assertAlmostEqual(s.result, 0.2, delta=0.04)
            self.assertLessEqual(len(path), 14)

    def test_never_steps_more_than_005(self):
        for truth in (0.05, 0.2, 0.29):
            s, path = bowl(truth, noise=0.03, seed=3)
            steps = [b - a for a, b in zip(path, path[1:])]
            self.assertTrue(all(abs(d) <= 0.05 + 1e-9 for d in steps), (truth, path))

    def test_refuses_steps_above_005(self):
        with self.assertRaises(search.StepRefused):
            search.check_step(TURN, 0.10, 0.16)
        with self.assertRaises(search.StepRefused):
            search.check_step(TURN, 0.28, 0.31)          # past the firmware cap
        with self.assertRaises(search.StepRefused):
            search.check_step(TURN, 0.0, -0.01)
        self.assertEqual(search.check_step(TURN, 0.10, 0.15), 0.15)
        self.assertEqual(search.check_step(TURN, 0.25, 0.10, revert=True), 0.10)  # back to a known value

    def test_halves_on_sign_flip(self):
        s = search.Search(TURN, 0.1)
        s.update(dict(value=0.1, residual=-0.2, floor=0.02, wobble=0.1))
        self.assertAlmostEqual(s.value, 0.15)
        s.update(dict(value=0.15, residual=0.2, floor=0.02, wobble=0.1))   # overshot: flip
        self.assertAlmostEqual(s.cap, 0.025)
        self.assertAlmostEqual(s.value, 0.125)

    def test_stops_after_two_reps_inside_the_noise(self):
        s = search.Search(TURN, 0.2)
        s.update(dict(value=0.2, residual=0.01, floor=0.02, wobble=0.1))
        self.assertEqual(s.status, "running")
        self.assertAlmostEqual(s.value, 0.2)                                # same value to confirm
        s.update(dict(value=0.2, residual=-0.015, floor=0.02, wobble=0.1))
        self.assertEqual(s.status, "converged")
        self.assertAlmostEqual(s.result, 0.2)

    def test_rolls_back_on_runaway(self):
        s, path = bowl(0.4, runaway_above=0.12)
        self.assertEqual(s.status, "rolled_back", s.why)
        self.assertLessEqual(s.value, 0.12)
        self.assertIsNone(s.result)
        self.assertIn("runaway", s.why)

    def test_first_runaway_steps_back_and_repeats(self):
        s = search.Search(TURN, 0.1)
        s.update(dict(value=0.1, residual=-0.2, floor=0.02, wobble=0.10))
        d = s.update(dict(value=0.15, residual=-0.2, floor=0.02, wobble=0.10, runaway=True, runaway_why="x"))
        self.assertEqual(s.status, "running")
        self.assertTrue(d["revert"])
        self.assertAlmostEqual(s.value, 0.1)

    def test_rolls_back_when_the_wobble_rises_twice(self):
        s = search.Search(TURN, 0.0)
        for v, w in ((0.0, 0.10), (0.05, 0.12), (0.10, 0.15)):
            d = s.update(dict(value=v, residual=-0.3, floor=0.02, wobble=w))
        self.assertEqual(s.status, "rolled_back")
        self.assertAlmostEqual(d["value"], 0.0)

    def test_reports_a_firmware_cap(self):
        s, path = bowl(0.6)
        self.assertEqual(s.status, "capped", s.why)
        self.assertAlmostEqual(s.value, TURN["hi"])
        self.assertIsNone(s.result)            # not saved as tuned
        self.assertIn("more than the firmware allows", s.why)

    def test_wobble_only_gain(self):
        g = gains.gain("fade")
        s = search.Search(g, 0.0)
        truth = 0.3
        while s.status == "running" and s.reps < 30:
            v = s.value
            s.update(dict(value=v, wobble=0.05 + (v - truth) ** 2))
        self.assertEqual(s.status, "converged", s.why)
        self.assertAlmostEqual(s.result, truth, delta=0.06)


class Reps(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tracks = {}
        for kind, comp in (("turn", 0.0), ("turn", 1.0), ("brake", 0.0), ("launch", 0.0), ("spin", 0.0)):
            c = {"turn": (0.2, 0.2, comp), "brake": (comp, 0.2, 0.2), "launch": (0.2, comp, 0.2),
                 "spin": (0.2, 0.2, 0.2)}[kind]
            cls.tracks[kind, comp] = reps.tracks_from_lines(sim.simulate(kind, comp=c, reps=4, drop=0.3))

    def found(self, kind, comp=0.0):
        return [(t, r) for t in self.tracks[kind, comp] for r in reps.find(t, kind)]

    def test_finds_every_rep_through_radio_loss(self):
        self.assertEqual(len(self.found("turn")), 4)
        self.assertGreaterEqual(len(self.found("brake")), 3)
        self.assertGreaterEqual(len(self.found("launch")), 3)
        self.assertEqual(len(self.found("spin")), 4)

    def test_turn_holds_are_the_held_part(self):
        for t, r in self.found("turn"):
            self.assertGreater(r.hold_s, 5.0)
            self.assertIn(r["direction"], (1, -1))

    def test_residual_sign(self):
        """Under-compensated (comp 0, body 0.5) reads negative; over (comp 1.0) positive."""
        under = [reps.score(t, r, TURN, 0.0)["residual"] for t, r in self.found("turn", 0.0)]
        over = [reps.score(t, r, TURN, 1.0)["residual"] for t, r in self.found("turn", 1.0)]
        self.assertTrue(all(x is not None and x < 0 for x in under), under)
        self.assertGreater(sorted(over)[len(over) // 2], 0, over)

    def test_body_estimate_near_truth(self):
        body = [reps.score(t, r, TURN, 0.0)["body"] for t, r in self.found("turn", 0.0)]
        self.assertAlmostEqual(sorted(body)[len(body) // 2], 0.5, delta=0.2)

    def test_score_fields(self):
        t, r = self.found("brake")[0]
        s = reps.score(t, r, gains.gain("brake"), 0.0)
        for k in ("wobble", "residual", "runaway", "hold_s", "speed", "value"):
            self.assertIn(k, s)
        self.assertGreater(s["from_speed"], 0.8)

    def test_nothing_found_while_disarmed(self):
        lines = [l.replace(",LEAN", ",DISARM") for l in sim.simulate("turn", reps=2)]
        T = reps.tracks_from_lines(lines)
        self.assertEqual(sum(len(reps.find(t, "turn")) for t in T), 0)

    def test_fill_bridges_short_gaps_only(self):
        self.assertEqual(reps.fill([1.0, None, None, 4.0]), [1.0, 2.0, 3.0, 4.0])
        self.assertEqual(reps.fill([1.0] + [None] * 6 + [8.0])[3], None)


class SetLine(unittest.TestCase):
    LINE = ("DBG SET 123456 why=boot b=0.200 bf=0.00 l=0.200 t=0.235 rf=1.88 rb=1.59 rl=2.10 rr=2.05 "
            "ifg=0.300 isg=0.350 iyg=0.340 ihz=0.80 iz=0.50 d=0")

    def test_parse(self):
        p = gains.parse_set_line(self.LINE)
        self.assertEqual(p["ms"], 123456)
        self.assertEqual(p["why"], "boot")
        self.assertIs(p["d"], False)
        self.assertAlmostEqual(p["values"]["Turn lean compensation"], 0.235)
        self.assertAlmostEqual(p["values"]["Intent side gain"], 0.35)
        self.assertAlmostEqual(p["reach"]["reach back"], 1.59)
        self.assertIsNone(gains.parse_set_line("DBG SETTINGS nothing"))

    def test_builds(self):
        lib = [dict(name="off", stamp="aaaa0001"), dict(name="D+C", stamp="aaaa0002"), dict(name="A3+C", stamp="aaaa0003")]
        self.assertIs(gains.d_build_for_stamp("aaaa0001", lib), False)
        self.assertIs(gains.d_build_for_stamp("aaaa0002", lib), True)
        self.assertIs(gains.d_build_for_stamp("aaaa0003", lib), False)
        self.assertIsNone(gains.d_build_for_stamp("ffffffff", lib))
        self.assertTrue(all(g["d"] for g in gains.visible(True)))
        self.assertEqual([g["id"] for g in gains.visible(False)][:3], [125, 97, 123])

    def test_every_gain_is_complete(self):
        for g in gains.GAINS:
            for k in ("name", "id", "lo", "hi", "move", "signal", "under", "over", "dbg", "step"):
                self.assertIn(k, g)
            self.assertLessEqual(g["step"], 0.1)
            self.assertIn(g["move"], reps.KINDS)


class Profiles(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "riders.json")

    def tearDown(self):
        shutil.rmtree(self.dir)

    def test_seeded_save_history_revert(self):
        with open(profiles.SEED, encoding="utf-8") as f:
            seed_before = f.read()
        p = profiles.Profiles(self.path)
        self.assertAlmostEqual(p.current("Mason")["Turn lean compensation"], 0.235)
        self.assertAlmostEqual(p.current("Brian")["Launch lean compensation"], 0.35)
        p.save("Mason", {"Turn lean compensation": 0.28}, "auto-tune test")
        self.assertAlmostEqual(p.current("Mason")["Turn lean compensation"], 0.28)
        self.assertAlmostEqual(p.current("Mason")["Braking lean compensation"], 0.2)   # merged
        self.assertEqual(len(p.get("Mason")["history"]), 1)
        again = profiles.Profiles(self.path)
        self.assertAlmostEqual(again.current("Mason")["Turn lean compensation"], 0.28)
        again.revert("Mason")
        self.assertAlmostEqual(again.current("Mason")["Turn lean compensation"], 0.235)
        self.assertEqual(len(again.get("Mason")["reverted"]), 1)
        self.assertIsNone(again.revert("Mason"))       # nothing further back
        with open(profiles.SEED, encoding="utf-8") as f:
            self.assertEqual(f.read(), seed_before)   # the tracked seed is never rewritten

    def test_diff(self):
        p = profiles.Profiles(self.path)
        d = p.diff("Mason", {"Turn lean compensation": 0.235, "Launch lean compensation": 0.0})
        names = {x[0] for x in d}
        self.assertEqual(names, {"Launch lean compensation", "Braking lean compensation"})


class Remote(unittest.TestCase):
    def test_script_limits(self):
        for preset in remote.PRESETS:
            sc = remote.Script.build(preset)
            lim = remote.PRESETS[preset]
            prev = None
            for k in range(int(sc.duration / 0.01)):
                v, w = sc.target(k * 0.01)
                self.assertLessEqual(abs(v), lim["v"] + 1e-9)
                self.assertLessEqual(abs(w), lim["w"] + 1e-9)
                if prev is not None:
                    self.assertLessEqual(abs(v - prev) / 0.01, lim["a"] + 1e-6)
                prev = v
            self.assertLess(sc.duration, 90)
        p, d = remote.PRESETS["parker"], remote.PRESETS["default"]
        self.assertEqual((p["v"], p["a"], p["w"]), (d["v"] / 2, d["a"] / 2, d["w"] / 2))

    def test_hard_limits_refused(self):
        for over in (dict(v=2.1), dict(a=2.5), dict(w=1.2), dict(v=0)):
            with self.assertRaises(remote.Refused):
                remote.Script.build("default", **over)

    def test_frames_round_trip_through_the_firmware_shaping(self):
        m = remote.Mapper(*remote.DEFAULT_EXPONENTS)
        sc = remote.Script.build("default", m)
        for t in range(0, int(sc.duration)):
            v, w = sc.target(t + 0.3)
            left, right = m.frame(v, w)
            self.assertLessEqual(max(abs(left), abs(right)), 1.0)
            pv, pw = m.predict(left, right, v)
            self.assertAlmostEqual(pv, v, delta=1e-3)
            self.assertAlmostEqual(pw, w, delta=1e-3)

    def test_packet(self):
        pkt = remote.drive_packet(0.5, -0.25)
        self.assertEqual(pkt, bytes.fromhex("00020102400" + "2e000"))

    def driver(self, telemetry=None):
        self.clock = [100.0]
        self.tele = telemetry or [0.05, "REMOTE", 0.0, 0.0]
        link = remote.FakeLink()
        d = remote.Driver(remote.Script.build("parker"), remote.Mapper(*remote.DEFAULT_EXPONENTS), link,
                          lambda: tuple(self.tele), now=lambda: self.clock[0])
        return d, link

    def run_for(self, d, seconds, beat=True):
        for _ in range(int(seconds / 0.025)):
            self.clock[0] += 0.025
            if beat:
                d.beat()
            if d.tick() not in ("countdown", "running"):
                break

    def test_no_start_without_the_dead_man(self):
        d, link = self.driver()
        with self.assertRaises(remote.Refused):
            d.start()
        self.assertEqual(link.frames, [])

    def test_countdown_sends_zeros_then_drives(self):
        d, link = self.driver()
        d.beat()
        d.start()
        self.run_for(d, remote.COUNTDOWN_S - 0.1)
        self.assertEqual(d.state, "countdown")
        self.assertTrue(all(f[1] == remote.drive_packet(0, 0) for f in link.frames))
        self.run_for(d, 6.0)
        self.assertEqual(d.state, "running")
        self.assertTrue(any(f[1] != remote.drive_packet(0, 0) for f in link.frames))

    def test_letting_go_stops_sending_within_200_ms(self):
        d, link = self.driver()
        d.beat()
        d.start()
        self.run_for(d, 8.0)
        n = len(link.frames)
        self.run_for(d, 1.0, beat=False)
        self.assertEqual(d.state, "stopped")
        self.assertIn("dead man", d.why)
        self.assertLessEqual(len(link.frames) - n, int(0.2 / 0.025) + 1)

    def test_watchdogs(self):
        for tele, word in (([0.05, "LEAN", 0.0, 0.0], "LEAN"), ([2.0, "REMOTE", 0.0, 0.0], "live data"),
                           ([0.05, "REMOTE", 1.5, 0.0], "m/s"), ([0.05, "REMOTE", 0.3, 1.0], "turn")):
            d, link = self.driver(tele)
            d.beat()
            d.start()
            self.run_for(d, 0.1)
            self.assertEqual(d.state, "stopped", tele)
            self.assertIn(word, d.why)

    def test_runs_to_the_end(self):
        d, link = self.driver()
        d.beat()
        d.start()
        self.run_for(d, remote.COUNTDOWN_S + d.script.duration + 2)
        self.assertEqual(d.state, "done")
        self.assertEqual(link.frames[-1][1], remote.drive_packet(0, 0))


class Fits(unittest.TestCase):
    def test_still_fit_on_the_real_script(self):
        body = (0.4, 0.25, 0.5)
        lines = sim.simulate_still(remote.Script.build("default"), body=body)
        r = fits.still(fits.tracks_for(lines=lines), {"brake": 0.2, "launch": 0.2, "turn": 0.235})
        self.assertTrue(r["ok"], r.get("why"))
        for k, truth in zip(("brake", "launch", "turn"), body):
            self.assertAlmostEqual(r["gains"][k]["fit"], truth, delta=0.15 * truth)
        self.assertTrue(r["gains"]["turn"]["above_cap"])
        self.assertAlmostEqual(r["gains"]["turn"]["next"], 0.3)                 # capped, 0.1 step
        self.assertAlmostEqual(r["gains"]["brake"]["next"], 0.3)                # 0.2 + at most 0.1

    def test_still_fit_says_why_when_there_is_no_run(self):
        r = fits.still(fits.tracks_for(lines=sim.simulate("turn", reps=1)))
        self.assertFalse(r["ok"])
        self.assertIn("REMOTE", r["why"])

    def test_turn_from_ride(self):
        r = fits.turn_from_ride(fits.tracks_for(lines=fits.L.simulate(seconds=300)), rounds=20)
        self.assertTrue(r["ok"])
        self.assertLess(r["lo"], r["turn"])
        self.assertIn("Rough", r["why"])


if __name__ == "__main__":
    unittest.main()
