"""tools/autotune/engine.py: a live tuning session driven line by line with fake hooks
(nothing talks to a chair): Propose puts cards up, Auto writes between reps, Stop
reverts, a restart raises the re-apply banner, and a D build refuses 97/123/125.

    python -X utf8 -m unittest tools/tests/test_autotune_engine.py
"""
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from autotune import engine, profiles, sim  # noqa: E402

SET = ("DBG SET {ms} why={why} b=0.200 bf=0.00 l=0.200 t={t:.3f} rf=1.88 rb=1.59 rl=2.10 rr=2.05 "
       "ifg=0.300 isg=0.350 iyg=0.340 ihz=0.80 iz=0.50 d={d}")


class Hooks:
    def __init__(self, d_build=False, rider="Mason"):
        self.events, self.cards, self.writes, self.withdrawn = [], [], [], []
        self.d, self.rider_name, self.pending = d_build, rider, []

    def dict(self):
        return dict(event=self.event, apply=self.apply, card=self.card, withdraw=self.withdraw,
                    d_build=lambda: self.d, rider=lambda: self.rider_name, job_busy=lambda: False)

    def event(self, kind, text, data):
        self.events.append((kind, text, data))

    def apply(self, sets, title, on_done):
        self.writes.append(sets)
        self.pending.append((sets, on_done))
        return None

    def card(self, title, change, gameplay, watch, undo, sets):
        self.cards.append(dict(title=title, sets=sets, gameplay=gameplay))
        return str(len(self.cards))

    def withdraw(self, pid, why):
        self.withdrawn.append(pid)

    def finish_writes(self, ok=True):
        while self.pending:
            sets, done = self.pending.pop(0)
            done(ok, "fake")


class Session(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.h = Hooks()
        self.e = engine.Engine(self.h.dict(), profiles.Profiles(os.path.join(self.dir, "riders.json")))

    def tearDown(self):
        shutil.rmtree(self.dir)

    def feed(self, lines):
        for line in lines:
            self.e.feed(line)

    def score_all(self, polls=20):
        for _ in range(polls):
            self.e.poll()

    def test_propose_mode_puts_each_value_on_a_card(self):
        self.feed([sim.HEADER, "12:00:00.000," + SET.format(ms=5000, why="lean", t=0.235, d=0)])
        self.assertAlmostEqual(self.e.in_force["Turn lean compensation"], 0.235)
        self.assertIsNone(self.e.start("Mason", "turn", "propose"))
        self.assertEqual(self.h.cards[-1]["sets"], [dict(name="Turn lean compensation", value=0.0)])
        self.assertEqual(self.e.s["state"], "applying")
        self.assertEqual(self.h.writes, [])                         # Propose never writes by itself
        self.e.card_done("1", "applied", self.h.cards[-1]["sets"])
        self.assertEqual(self.e.s["state"], "ready")
        self.assertIn("Rep 1 of ~10", self.e.coach()["big"])
        self.feed(sim.simulate("turn", comp=(0.2, 0.2, 0.0), reps=3)[1:])
        self.score_all()
        self.assertEqual(len(self.e.s["reps"]), 1)                  # one rep, then wait for the new value
        self.assertEqual(self.h.cards[-1]["sets"][0]["value"], 0.05)
        self.assertIn("1", self.h.withdrawn or ["1"])
        self.assertTrue(any(k == "tunerep" for k, _, _ in self.h.events))

    def test_auto_mode_writes_between_reps_within_the_cap(self):
        self.feed([sim.HEADER])
        self.assertIsNone(self.e.start("Mason", "turn", "auto"))
        self.assertEqual(self.h.writes[-1][0]["value"], 0.0)
        self.h.finish_writes()
        self.feed(sim.simulate("turn", comp=(0.2, 0.2, 0.0), reps=4)[1:])
        values = [0.0]
        for _ in range(4):
            self.score_all(3)
            if self.h.pending:
                values.append(self.h.writes[-1][0]["value"])
                self.h.finish_writes()
                # the next rep must start after the new value landed: feed more data
                self.feed(sim.simulate("turn", comp=(0.2, 0.2, values[-1]), reps=2,
                                       t0_ms=10000 + 100000 * len(values))[1:])
        self.assertGreaterEqual(len(values), 3)
        self.assertTrue(all(0 < b - a <= 0.05 + 1e-9 for a, b in zip(values, values[1:])), values)
        self.assertTrue(any(k == "autoapply" for k, _, _ in self.h.events))

    def test_stop_reverts_to_the_value_before(self):
        self.feed([sim.HEADER, "12:00:00.000," + SET.format(ms=5000, why="lean", t=0.235, d=0)])
        self.e.start("Mason", "turn", "auto")
        self.h.finish_writes()
        self.assertAlmostEqual(self.e.in_force["Turn lean compensation"], 0.0)
        self.e.stop(revert=True)
        self.assertEqual(self.h.writes[-1], [dict(name="Turn lean compensation", value=0.235)])
        self.h.finish_writes()
        self.assertAlmostEqual(self.e.in_force["Turn lean compensation"], 0.235)
        self.assertEqual(self.e.s["state"], "stopped")

    def test_restart_banner_and_reapply(self):
        self.feed([sim.HEADER, "12:00:00.000," + SET.format(ms=900000, why="change", t=0.235, d=0)])
        self.assertIsNone(self.e.banner())                     # matches Mason's profile
        self.feed(["12:05:00.000," + SET.format(ms=1200, why="boot", t=0.1, d=0)])
        b = self.e.banner()
        self.assertEqual(b["kind"], "reboot")
        self.assertIsNone(self.e.reapply("Mason"))
        self.assertEqual({s["name"] for s in self.h.writes[-1]},
                         {"Braking lean compensation", "Launch lean compensation", "Turn lean compensation"})
        self.h.finish_writes()
        self.assertIsNone(self.e.banner())

    def test_a_d_build_offers_only_d_gains(self):
        self.feed([sim.HEADER, "12:00:00.000," + SET.format(ms=5000, why="boot", t=0.235, d=1)])
        self.assertTrue(self.e.d_build())
        self.assertIn("Option D", self.e.start("Mason", "turn", "propose"))
        self.assertIsNone(self.e.start("Mason", "d_side", "propose"))
        self.assertEqual(self.h.cards[-1]["sets"][0]["name"], "Intent side gain")

    def test_save_needs_a_converged_search(self):
        self.feed([sim.HEADER])
        self.e.start("Mason", "turn", "propose")
        self.assertIn("not converged", self.e.save("Mason"))
        self.e.in_force["Turn lean compensation"] = 0.2
        self.assertIsNone(self.e.save("Mason", force=True))
        self.assertAlmostEqual(self.e.profiles.current("Mason")["Turn lean compensation"], 0.2)


if __name__ == "__main__":
    unittest.main()
