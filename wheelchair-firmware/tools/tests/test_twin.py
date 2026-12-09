"""tools/twin.py and tools/twin/: the chair twin (real main.cpp in closed loop).

- The glue in tools/twin/twin_fw.cpp mirrors three small pieces of main.cpp
  (mode-change resets, the IMU feed, the short CAL press). If one of them
  changes, the hash check here fails: re-check twin_fw.cpp, then update the hash.
- The closed loop behaves like a chair: still with no lean, forward with a
  forward lean, backward with a back lean, spinning with a side lean.
- The scoreboard runs every manoeuvre in well under a minute.
- With the chair's SD logs on this laptop: the open-loop replay through the
  real firmware reproduces LEAN0022's logged commands.
Needs the native-test compiler (zig on Windows); skipped without one.

    python -X utf8 -m unittest tools.tests.test_twin
"""
import hashlib
import os
import sys
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
import run_tests  # noqa: E402
import twin  # noqa: E402
import twin_core as tc  # noqa: E402

HAVE_CXX = run_tests.pick_compiler(None)[0] is not None

# sha256[:16] of the main.cpp text twin_fw.cpp mirrors (see its header comment).
MIRRORED = {
    "applySeatedLatch": "42fd782720477857",  # twin_fw.cpp setMode(): the resets on a mode change
    "updateGyroYaw": "f1c71c08c9f28d34",     # twin_fw.cpp imuYaw(): how the IMU reaches gyroYaw[]
    "cal-press": "cf93f979e5d6ad8e",         # twin_fw.cpp calibrate(): updateDrive's CAL press branch
}


def mirrored_text():
    with open(os.path.join(ROOT, "src", "main.cpp"), encoding="utf-8") as f:
        s = f.read()

    def body(sig):
        i = s.index(sig)
        return s[i:s.index("\n}\n", i) + 3]

    i = s.index("    if (modeState.current() == LEAN && leanMode.isSeated() && calibrationRequested)")
    j = s.index("    const float dt = period / 1000.0f;", i)
    return {"applySeatedLatch": body("static void applySeatedLatch()"),
            "updateGyroYaw": body("static void updateGyroYaw(uint32_t now)"), "cal-press": s[i:j]}


def scenario(intent, duration, lead=None):
    plant, rider, _ = twin.params()
    pts = [(t, dx, dy) for t, dx, dy in intent]
    return twin.scenario("spin180", pts, plant, rider, "mason", {}, 1, lead or ()).replace(
        "E,2.5", f"E,{duration}")


class Mirrored(unittest.TestCase):
    def test_main_cpp_pieces_the_glue_mirrors_are_unchanged(self):
        for name, text in mirrored_text().items():
            got = hashlib.sha256(text.encode()).hexdigest()[:16]
            self.assertEqual(got, MIRRORED[name], f"main.cpp {name} changed: re-check tools/twin/twin_fw.cpp "
                                                  f"against it, then set MIRRORED['{name}'] = '{got}'")


@unittest.skipUnless(HAVE_CXX, "no C++ compiler")
class ClosedLoop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exe = tc.build("here", quiet=True)

    def run_intent(self, intent, duration):
        rows = twin.run_sim(self.exe, scenario(intent, duration))
        return [r for r in rows if r["t"] >= 0]

    def test_no_lean_stays_put(self):
        rows = self.run_intent([(0, 0.0, 0.0), (3, 0.0, 0.0)], 3)
        self.assertLess(max(abs(r["v"]) for r in rows), 0.02)
        self.assertLess(max(abs(r["yawRate"]) for r in rows), 0.05)

    def test_forward_then_back(self):
        rows = self.run_intent([(0, 0.0, 1.5), (3, 0.0, 1.5), (3.05, 0.0, -1.5), (7, 0.0, -1.5)], 7)
        top = max(r["v"] for r in rows if r["t"] <= 3)
        self.assertGreater(top, 1.0)
        self.assertLess(min(r["v"] for r in rows), -0.3)
        # Mason's back lean reads zero while the chair stops (README 12/08): the body is thrown forward.
        braking = [r for r in rows if 3.1 <= r["t"] <= 3.5]
        self.assertTrue(any(r["bodyY"] > 0.2 for r in braking))

    def test_side_lean_spins(self):
        rows = self.run_intent([(0, -1.9, 0.0), (2.5, -1.9, 0.0)], 2.5)
        self.assertGreater(max(abs(r["yawRate"]) for r in rows) * twin.DEG, 60)


@unittest.skipUnless(HAVE_CXX, "no C++ compiler")
class Scoreboard(unittest.TestCase):
    def test_every_manoeuvre_well_under_a_minute(self):
        exe = tc.build("here", quiet=True)
        start = time.monotonic()
        res = twin.score(exe, examples=2)
        took = time.monotonic() - start
        self.assertLess(took, 30)
        self.assertEqual(set(res), set(twin.MANOEUVRES))


def have_logs():
    try:
        tc.sd_dir()
        return True
    except SystemExit:
        return False


@unittest.skipUnless(HAVE_CXX and have_logs(), "needs a C++ compiler and the SD logs")
class ReplayMatchesTheLog(unittest.TestCase):
    def test_lean0022_through_d655fff7(self):
        rd = tc.ride("LEAN0022")
        rows, _ = tc.replay(tc.build("fixes3", quiet=True), rd)
        err = [abs(lr["speed"] - r["speed"]) for i, (lr, r) in enumerate(zip(rd.rows, rows))
               if lr["mode"] == "LEAN" and not lr["stopped"] and rd.valid[i]]
        sent = [abs(lr["sentL"] - r["sentL"]) for i, (lr, r) in enumerate(zip(rd.rows, rows))
                if lr["mode"] == "LEAN" and not lr["stopped"] and rd.valid[i]]
        self.assertGreater(sum(e <= 0.01 for e in err) / len(err), 0.90)
        self.assertGreater(sum(e <= 1.0 for e in sent) / len(sent), 0.80)


if __name__ == "__main__":
    unittest.main()
